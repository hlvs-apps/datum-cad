// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_Part`: a product with everything that hangs on it down to the representation of its shape.
//!
//! The C++ has a function for each entity, one for each of its texts and one to change each text. Here are those for the
//! entities; the texts are their fields: `PDFid()` is `model[part.pdf(model)?].id`, `SetPid(s)` is
//! `model[part.product(model)?].id = s`.

use crate::destep::StepSchema;
use crate::entities::step_basic::*;
use crate::entities::step_repr::PropertyDefinitionRepresentation;
use crate::entities::step_repr::{CharacterizedDefinition, ProductDefinitionShape, PropertyDefinition, RepresentedDefinition};
use crate::entities::step_shape::{ShapeDefinitionRepresentation, ShapeRepresentation};
use crate::entities::{text, Handle, Text, ToAny};
use crate::step_data::StepModel;

#[derive(Clone, Copy, Debug, Default)]
pub struct Part {
    /// `SDRValue`. `IsDone` is whether it is there.
    pub sdr: Handle<ShapeDefinitionRepresentation>,
    /// `PRPC`: only there after [`Part::make_sdr`].
    pub prpc: Handle<ProductRelatedProductCategory>,
}

impl Part {
    /// Makes the product that has the shape `sr`, which may come later. Its id is its name.
    pub fn make_sdr(
        model: &mut StepModel,
        sr: impl Into<Handle<ShapeRepresentation>>,
        name: Text,
        ac: Handle<ApplicationContext>,
    ) -> Self {
        let schema = model.parameters.write_schema;
        let element = |name: &str| ApplicationContextElement { name: text(name), frame_of_reference: ac };

        let pc = ProductContext { base: element(""), discipline_type: text("mechanical") };
        let pc = match schema {
            StepSchema::Ap214Cd | StepSchema::Ap203 => model.make(MechanicalContext { base: pc }).into(),
            StepSchema::Ap214Dis | StepSchema::Ap214Is | StepSchema::Ap242Dis => model.make(pc),
        };
        let product = model.make(Product { id: name.clone(), name, description: text(""), frame_of_reference: vec![Some(pc)] });

        let pdf = ProductDefinitionFormation { id: text(""), description: text(""), of_product: Some(product) };
        let pdf = match schema {
            StepSchema::Ap203 => {
                let source = Source::NotKnown;
                model.make(ProductDefinitionFormationWithSpecifiedSource { base: pdf, make_or_buy: source }).into()
            }
            _ => model.make(pdf),
        };

        let pdc = |name| ProductDefinitionContext { base: element(name), life_cycle_stage: text("design") };
        let pdc = match schema {
            StepSchema::Ap203 => model.make(DesignContext { base: pdc("") }).into(),
            _ => model.make(pdc("part definition")),
        };
        let pd = model.make(ProductDefinition {
            id: text("design"),
            description: text(""),
            formation: Some(pdf),
            frame_of_reference: Some(pdc),
        });
        let pds = model.make(ProductDefinitionShape {
            base: PropertyDefinition { name: text(""), description: text(""), definition: CharacterizedDefinition(pd.to_any()) },
        });
        let sdr = model.make(ShapeDefinitionRepresentation {
            base: PropertyDefinitionRepresentation {
                definition: RepresentedDefinition(pds.to_any()),
                used_representation: sr.into().map(Into::into),
            },
        });

        let name = if schema == StepSchema::Ap203 { "detail" } else { "part" };
        let prpc = ProductRelatedProductCategory {
            base: ProductCategory { name: text(name), description: None },
            products: vec![Some(product)],
        };
        let prpc = match schema {
            StepSchema::Ap214Cd => model.make(ProductType { base: prpc }).into(),
            _ => model.make(prpc),
        };
        Self { sdr: Some(sdr), prpc: Some(prpc) }
    }

    /// `ReadSDR`.
    pub fn read_sdr(sdr: Handle<ShapeDefinitionRepresentation>) -> Self {
        Self { sdr, prpc: None }
    }

    /// `SRValue`.
    pub fn sr(&self, model: &StepModel) -> Handle<ShapeRepresentation> {
        model.cast(model[self.sdr?].base.used_representation)
    }

    pub fn pds(&self, model: &StepModel) -> Handle<ProductDefinitionShape> {
        model.cast(model[self.sdr?].base.definition)
    }

    pub fn pd(&self, model: &StepModel) -> Handle<ProductDefinition> {
        super::product_definition(model, self.sdr?)
    }

    pub fn pdc(&self, model: &StepModel) -> Handle<ProductDefinitionContext> {
        model[self.pd(model)?].frame_of_reference
    }

    pub fn pdf(&self, model: &StepModel) -> Handle<ProductDefinitionFormation> {
        model[self.pd(model)?].formation
    }

    pub fn product(&self, model: &StepModel) -> Handle<Product> {
        model[self.pdf(model)?].of_product
    }

    pub fn pc(&self, model: &StepModel) -> Handle<ProductContext> {
        *model[self.product(model)?].frame_of_reference.first()?
    }

    pub fn ac(&self, model: &StepModel) -> Handle<ApplicationContext> {
        model[self.pc(model)?].base.frame_of_reference
    }
}
