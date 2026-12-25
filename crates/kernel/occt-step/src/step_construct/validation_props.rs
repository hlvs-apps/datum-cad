// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_ValidationProps`: area, volume and centre of a shape, written beside it for a check.
//!
//! Left out: `SetAssemblyShape`, which nothing in the C++ asks for.

use super::UnitContext;
use crate::api_header_section::add_schema_identifier;
use crate::destep::StepSchema;
use crate::entities::step_basic::{
    DerivedUnit, DerivedUnitElement, NamedUnit, ProductDefinition, SiPrefix, SiUnit, SiUnitAndLengthUnit, SiUnitName, Unit,
};
use crate::entities::step_geom::{CartesianPoint, GeometricRepresentationItem};
use crate::entities::step_repr::{
    CharacterizedDefinition, MeasureRepresentationItem, NextAssemblyUsageOccurrence, ProductDefinitionShape, PropertyDefinition,
    PropertyDefinitionRepresentation, Representation, RepresentationContext, RepresentationItem, RepresentationRelationship,
    RepresentedDefinition, ShapeAspect,
};
use crate::entities::step_shape::{ShapeDefinitionRepresentation, ShapeRepresentation};
use crate::entities::{text, EntityClass, Handle, Logical, Ref, SelectType, ToAny};
use crate::error::Result;
use crate::step_control::WorkSession;
use crate::step_data::{MemberClass, SelectMember, StepFactors, StepModel};
use crate::transfer::BinderResult;
use occt_gp::Pnt;
use occt_topo::{Shape, ShapeEnum};

#[derive(Clone, Copy, Debug, Default)]
pub struct ValidationProps {
    area_unit: Unit,
    vol_unit: Unit,
}

fn shape_of_sdr(model: &StepModel, sdr: Ref<ShapeDefinitionRepresentation>) -> Handle<ProductDefinitionShape> {
    model.cast(model[sdr].base.definition)
}

impl ValidationProps {
    /// `AddProp` for a shape. `instance`: for a component of an assembly, for which OCCT finds nothing.
    pub fn add_prop(
        ws: &mut WorkSession,
        shape: &Shape,
        prop: Ref<RepresentationItem>,
        description: &str,
        instance: bool,
    ) -> Result<bool> {
        let Some((target, context)) = Self::find_target(ws, shape, instance)? else { return Ok(false) };
        Self::add_prop_to(ws, target, context, prop, description);
        Ok(true)
    }

    /// `AddProp` for what a property can belong to.
    pub fn add_prop_to(
        ws: &mut WorkSession,
        target: CharacterizedDefinition,
        context: Handle<RepresentationContext>,
        prop: Ref<RepresentationItem>,
        description: &str,
    ) {
        let model = &mut ws.model;
        let property = model.make(PropertyDefinition {
            name: text("geometric validation property"),
            description: text(description),
            definition: target,
        });
        let representation =
            model.make(Representation { name: text(description), items: vec![Some(prop)], context_of_items: context });
        let all = model.make(PropertyDefinitionRepresentation {
            definition: RepresentedDefinition(property.to_any()),
            used_representation: Some(representation),
        });
        model.add_with_refs(all);
        if model.parameters.write_schema == StepSchema::Ap203 {
            add_schema_identifier(model, "GEOMETRIC_VALIDATION_PROPERTIES_MIM");
        }
    }

    /// The square or cube of a millimetre, made the first time.
    fn unit(model: &mut StepModel, unit: &mut Unit, exponent: f64) -> Unit {
        if !model.is_kind(*unit, DerivedUnit::CLASS) {
            let base = SiUnit { base: NamedUnit::default(), prefix: Some(SiPrefix::Milli), name: SiUnitName::Metre };
            let mm = model.make(SiUnitAndLengthUnit { base });
            let element = model.make(DerivedUnitElement { unit: Some(mm.into()), exponent });
            *unit = Unit(model.make(DerivedUnit { elements: vec![Some(element)] }).to_any());
        }
        *unit
    }

    fn add_measure(ws: &mut WorkSession, shape: &Shape, value: f64, unit: Unit, words: [&str; 3]) -> Result<bool> {
        let [measure, name, description] = words;
        let value = ws.model.make(SelectMember::named_real(MemberClass::Measure, measure, value));
        let item = ws.model.make(MeasureRepresentationItem {
            base: RepresentationItem { name: text(name) },
            value_component: Some(value),
            unit_component: unit,
        });
        Self::add_prop(ws, shape, item.into(), description, false)
    }

    /// `AddArea`.
    pub fn add_area(&mut self, ws: &mut WorkSession, shape: &Shape, area: f64) -> Result<bool> {
        let unit = Self::unit(&mut ws.model, &mut self.area_unit, 2.);
        Self::add_measure(ws, shape, area, unit, ["AREA_MEASURE", "surface area measure", "surface area"])
    }

    /// `AddVolume`.
    pub fn add_volume(&mut self, ws: &mut WorkSession, shape: &Shape, volume: f64) -> Result<bool> {
        let unit = Self::unit(&mut ws.model, &mut self.vol_unit, 3.);
        Self::add_measure(ws, shape, volume, unit, ["VOLUME_MEASURE", "volume measure", "volume"])
    }

    /// `AddCentroid`.
    pub fn add_centroid(ws: &mut WorkSession, shape: &Shape, point: &Pnt, instance: bool) -> Result<bool> {
        let point = ws.model.make(CartesianPoint::new3d("centre point", point.x(), point.y(), point.z()));
        Self::add_prop(ws, shape, point.into(), "centroid", instance)
    }

    /// `FindTarget`: what the property of a shape belongs to, with the context of its representation. A part of a product
    /// gets a `ShapeAspect` for that, which is put into the model.
    pub fn find_target(
        ws: &mut WorkSession,
        shape: &Shape,
        instance: bool,
    ) -> Result<Option<(CharacterizedDefinition, Handle<RepresentationContext>)>> {
        if instance || shape.is_null() {
            return Ok(None);
        }
        let graph = ws.tp.graph.clone();
        let model = &ws.model;
        if shape.shape_type() == ShapeEnum::Compound {
            if let Some(pd) = ws.fp.find_typed::<ProductDefinition>(model, shape) {
                let pds = graph.sharings_of::<ProductDefinitionShape>(model, pd).next();
                return Ok(pds.map(|p| (CharacterizedDefinition(p.to_any()), None)));
            }
            let Some(sr) = ws.fp.find_typed::<ShapeRepresentation>(model, shape) else { return Ok(None) };
            let of_representation = |sr| {
                graph.sharings_of::<ShapeDefinitionRepresentation>(model, sr).find_map(|sdr| shape_of_sdr(model, sdr))
            };
            let pds = of_representation(sr).or_else(|| {
                graph.sharings_of::<RepresentationRelationship>(model, sr).find_map(|r| {
                    let relation = &model[r];
                    let first = relation.rep1.to_any() == sr.to_any();
                    let other = if first { relation.rep2 } else { relation.rep1 };
                    of_representation(model.cast::<ShapeRepresentation>(other)?)
                })
            });
            return Ok(pds.map(|p| (CharacterizedDefinition(p.to_any()), model[sr].context_of_items)));
        }

        let Some(item) = ws.fp.find_typed::<GeometricRepresentationItem>(model, shape) else { return Ok(None) };
        let mut context = None;
        let mut pds = None;
        for sr in graph.sharings_of::<ShapeRepresentation>(model, item) {
            context = model[sr].context_of_items;
            if let Some(sdr) = graph.sharings_of::<ShapeDefinitionRepresentation>(model, sr).last() {
                pds = shape_of_sdr(model, sdr);
            }
            if pds.is_some() {
                break;
            }
        }
        if pds.is_none() {
            return Ok(None);
        }
        let there = ws.fp.find(shape).and_then(|b| {
            let mut aspects = b.transients().filter_map(|r| model.cast::<ShapeAspect>(r));
            aspects.find(|&a| model[a].of_shape == pds)
        });
        if let Some(aspect) = there {
            if context.is_none() {
                let mut users = graph.sharings_of::<ShapeDefinitionRepresentation>(model, pds);
                context = users.find_map(|sdr| model[model[sdr].used_representation?].context_of_items);
            }
            return Ok(Some((CharacterizedDefinition(aspect.to_any()), context)));
        }

        let model = &mut ws.model;
        let aspect = model.make(ShapeAspect {
            name: text(""),
            description: text(""),
            of_shape: pds,
            product_definitional: Logical::False,
        });
        let target = CharacterizedDefinition(aspect.to_any());
        let property = model.make(PropertyDefinition {
            name: text("shape with specific properties"),
            description: text("properties for subshape"),
            definition: target,
        });
        let base = Representation { name: text(""), items: vec![Some(item.into())], context_of_items: context };
        let sr = model.make(ShapeRepresentation { base });
        let sdr = model.make(ShapeDefinitionRepresentation {
            base: PropertyDefinitionRepresentation {
                definition: RepresentedDefinition(property.to_any()),
                used_representation: Some(sr.into()),
            },
        });
        ws.fp.process.find_else_bind(shape).results.push(BinderResult::Transient(aspect.any()));
        ws.model.add_with_refs(sdr);
        Ok(Some((target, context)))
    }

    /// `LoadProps`: the properties of a file that were written for a check. Old files write underscores in their name.
    pub fn load_props(model: &StepModel) -> Vec<Ref<PropertyDefinitionRepresentation>> {
        let is_check = |r: &Ref<PropertyDefinitionRepresentation>| {
            let name = model.get::<PropertyDefinition>(model[*r].definition).and_then(|p| p.name.as_deref());
            name.map_or(true, |n| n.replace('_', " ").to_ascii_lowercase() == "geometric validation property")
        };
        model.entities_of().filter(is_check).collect()
    }

    /// `GetPropNAUO`: the component of an assembly that a property belongs to.
    pub fn prop_nauo(ws: &WorkSession, pd: Ref<PropertyDefinition>) -> Handle<NextAssemblyUsageOccurrence> {
        let model = &ws.model;
        let pds = model.cast::<ProductDefinitionShape>(model[pd].definition)?;
        ws.tp.graph.shareds(model, pds).into_iter().find_map(|r| model.cast(r))
    }

    /// `GetPropPD`: the product that a property belongs to.
    pub fn prop_pd(ws: &WorkSession, pd: Ref<PropertyDefinition>) -> Handle<ProductDefinition> {
        let (model, graph) = (&ws.model, &ws.tp.graph);
        let product = |r| graph.shareds(model, r).into_iter().find_map(|r| model.cast::<ProductDefinition>(r));
        let definition = model[pd].definition;
        if let Some(pds) = model.cast::<ProductDefinitionShape>(definition) {
            return product(pds.any());
        }
        let aspect = model.cast::<ShapeAspect>(definition)?;
        let mut found = None;
        for &user in graph.sharings(aspect) {
            let Some(property) = model.cast::<PropertyDefinition>(user) else { break };
            found = found.or_else(|| product(property.any()));
        }
        found
    }

    /// `GetPropShape` for a product.
    pub fn shape_of_product(ws: &WorkSession, pd: Ref<ProductDefinition>) -> Option<Shape> {
        ws.tp.shape_result(pd).cloned()
    }

    /// `GetPropShape` for a property.
    pub fn shape_of_prop(ws: &WorkSession, pd: Ref<PropertyDefinition>) -> Option<Shape> {
        Self::shape_of_product(ws, Self::prop_pd(ws, pd)?)
    }

    /// `GetPropReal`: the number, and whether it is an area (else a volume).
    pub fn prop_real(model: &StepModel, item: Ref<RepresentationItem>, factors: &StepFactors) -> Result<Option<(f64, bool)>> {
        let Some(measure) = model.get::<MeasureRepresentationItem>(item) else { return Ok(None) };
        let Some(value) = measure.value_component.map(|v| &model[v]) else { return Ok(None) };
        let mut scale = 1.;
        if let Some(unit) = model.get::<DerivedUnit>(measure.unit_component) {
            for element in unit.elements.iter().flatten().map(|&e| &model[e]) {
                let mut unit = UnitContext::default();
                unit.compute_factors_of_unit(model, element.unit, factors)?;
                if unit.length_done {
                    scale *= unit.length_factor.powf(element.exponent);
                }
            }
        } else if let Some(unit) = model.cast::<NamedUnit>(measure.unit_component.value()) {
            let mut context = UnitContext::default();
            context.compute_factors_of_unit(model, Some(unit), factors)?;
            if context.area_done {
                scale = context.area_factor;
            }
            if context.volume_done {
                scale = context.volume_factor;
            }
        }
        let is_area = match value.name() {
            "AREA_MEASURE" => true,
            "VOLUME_MEASURE" => false,
            _ => return Ok(None),
        };
        Ok(Some((value.real() * scale, is_area)))
    }

    /// `GetPropPnt`.
    pub fn prop_pnt(
        model: &StepModel,
        item: Ref<RepresentationItem>,
        context: Handle<RepresentationContext>,
        factors: &StepFactors,
    ) -> Result<Option<Pnt>> {
        let Some(&[x, y, z]) = model.get::<CartesianPoint>(item).map(|p| p.coordinates.as_slice()) else { return Ok(None) };
        let mut point = Pnt::new(x, y, z);
        if let Some(units) = UnitContext::units(model, context) {
            let mut unit = UnitContext::default();
            unit.compute_factors(model, Some(units), factors)?;
            point.scale(&Pnt::new(0., 0., 0.), unit.length_factor);
        }
        Ok(Some(point))
    }
}
