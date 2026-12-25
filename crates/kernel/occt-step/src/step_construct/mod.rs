// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct`: products, links between them, units, colours, external files, as they are written into a file and found
//! in one.
//!
//! Left out: `STEPConstruct_AP203Context` (who released a product and when, only for files of the schema AP203),
//! `STEPConstruct_DataMapOfAsciiStringTransient` and the like, `STEPConstruct_Tool` (a parameter `ws` stands for it).

mod assembly;
mod context_tool;
mod extern_refs;
mod part;
mod rendering_properties;
mod styles;
mod unit_context;
mod validation_props;

pub use assembly::{Assembly, Placing};
pub use context_tool::ContextTool;
pub use extern_refs::{names_step, ExternRefs};
pub use part::Part;
pub use rendering_properties::RenderingProperties;
pub use styles::{ColorMap, StyleColours, Styles};
pub use unit_context::UnitContext;
pub use validation_props::ValidationProps;

use crate::entities::step_basic::{ProductDefinition, ProductDefinitionRelationship};
use crate::entities::step_repr::{PropertyDefinition, RepresentationItem};
use crate::entities::step_shape::{ContextDependentShapeRepresentation, ShapeDefinitionRepresentation};
use crate::entities::{Handle, Ref};
use crate::step_data::StepModel;
use crate::transfer::{Binder, FinderProcess, TransientProcess};
use occt_topo::{Location, Shape};

/// `STEPConstruct::FindEntity`: the item that was written for a shape.
pub fn find_entity(model: &StepModel, fp: &FinderProcess, shape: &Shape) -> Handle<RepresentationItem> {
    fp.find_typed(model, shape)
}

/// `STEPConstruct::FindEntity` with a location: if there is no item for the shape where it stands, the one of the shape
/// without its location. The location that comes back is the one with which the item was found.
pub fn find_entity_at(model: &StepModel, fp: &FinderProcess, shape: &Shape) -> (Handle<RepresentationItem>, Location) {
    let location = shape.location().clone();
    let item = fp.find_typed(model, shape);
    if item.is_some() || location.is_identity() {
        return (item, location);
    }
    let mut at_origin = shape.clone();
    at_origin.set_location(Location::default());
    (fp.find_typed(model, &at_origin), Location::default())
}

/// `STEPConstruct::FindShape`: the shape that was made of an item.
pub fn find_shape(tp: &TransientProcess, item: Ref<RepresentationItem>) -> Option<Shape> {
    tp.shape_result(item).cloned()
}

/// `STEPConstruct::FindCDSR`: among the results of a component, the one that puts it into this assembly.
pub fn find_cdsr(
    model: &StepModel,
    component: &Binder,
    assembly_sdr: Ref<ShapeDefinitionRepresentation>,
) -> Handle<ContextDependentShapeRepresentation> {
    let assembly = product_definition(model, assembly_sdr)?;
    component.transients().find_map(|r| {
        let cdsr = model.cast::<ContextDependentShapeRepresentation>(r)?;
        let shape = model[cdsr].represented_product_relation?;
        let usage = model.get::<ProductDefinitionRelationship>(model.get::<PropertyDefinition>(shape)?.definition)?;
        (model.cast(usage.relating_product_definition) == Some(assembly)).then_some(cdsr)
    })
}

/// The product definition of a representation: `SDR->Definition().PropertyDefinition()->Definition().ProductDefinition()`.
pub fn product_definition(model: &StepModel, sdr: Ref<ShapeDefinitionRepresentation>) -> Handle<ProductDefinition> {
    model.cast(model.get::<PropertyDefinition>(model[sdr].base.definition)?.definition)
}
