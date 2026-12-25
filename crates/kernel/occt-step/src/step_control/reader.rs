// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_Reader` with `XSControl_Reader`: reads a file and translates its roots into shapes.

use super::actor_read::shape_of_aspect;
use super::{ActorRead, WorkSession};
use crate::api_header_section::make_header;
use crate::destep::{Parameters, ProductContext};
use crate::entities::step_basic::*;
use crate::entities::step_repr::*;
use crate::entities::step_shape::{ManifoldSolidBrep, ShapeDefinitionRepresentation, ShapeRepresentation, ShellBasedSurfaceModel};
use crate::entities::{Any, EntityClass, Handle, Ref, ToAny};
use crate::error::{Result, StepError};
use crate::interface::Graph;
use crate::step_construct::UnitContext;
use crate::step_data::StepModel;
use crate::step_file::step_file_read;
use occt_topo::{Builder, Shape};

#[derive(Default)]
pub struct Reader {
    pub ws: WorkSession,
    pub actor: ActorRead,
    /// `theroots`, once they were looked for.
    roots: Option<Vec<Ref<Any>>>,
    shapes: Vec<Shape>,
}

/// The names and factors of the units of length, plane angle and solid angle.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Units {
    pub names: [String; 3],
    pub factors: [f64; 3],
}

impl Reader {
    /// `ReadFile`.
    pub fn read_file(&mut self, path: &str, parameters: Parameters) -> Result<()> {
        let text = std::fs::read(path).map_err(|e| StepError::File(format!("{path}: {e}")))?;
        self.read(path, text, parameters)
    }

    /// `ReadStream`: `name` stands for the path.
    pub fn read(&mut self, name: &str, text: Vec<u8>, parameters: Parameters) -> Result<()> {
        let mut model = StepModel::new(parameters);
        make_header(&mut model, "");
        step_file_read(text, &mut model)?;
        self.ws = WorkSession::of_model(model);
        name.clone_into(&mut self.ws.loaded_file);
        self.actor.forget();
        self.roots = None;
        self.shapes.clear();
        Ok(())
    }

    /// `STEPControl_Reader::NbRootsForTransfer` with `RootForTransfer`: the products that belong to no other one, and what
    /// else is to be read.
    pub fn roots_for_transfer(&mut self) -> Result<&[Ref<Any>]> {
        if self.roots.is_none() {
            let roots = find_roots(&self.ws.model, &self.ws.tp.graph);
            self.ws.tp.roots.extend(&roots);
            self.roots = Some(roots);
        }
        Ok(self.roots.as_deref().unwrap_or_default())
    }

    /// `XSControl_Reader::TransferOneRoot`: `num` from 1 on. `false`: there is no such root, or it gave no shape.
    pub fn transfer_one_root(&mut self, num: usize) -> Result<bool> {
        let root = num.checked_sub(1).and_then(|i| self.roots_for_transfer().ok()?.get(i).copied());
        self.transfer_entity(root)
    }

    /// `XSControl_Reader::TransferEntity`: translates any entity and adds its shape, also a null one.
    pub fn transfer_entity(&mut self, start: Handle<Any>) -> Result<bool> {
        let Some(start) = start else { return Ok(false) };
        let WorkSession { model, tp, .. } = &mut self.ws;
        self.actor.transferring(model, start, tp)?;
        // What is to be translated is known to be used by somebody.
        if !tp.is_bound(start) {
            return Ok(false);
        }
        let shape = tp.shape_result(start).cloned().unwrap_or_default();
        let angle = model.parameters.encode_reg_angle * std::f64::consts::PI / 180.;
        if angle > 0. && !shape.is_null() {
            occt_shapefix::shapefix::encode_regularity(&shape, angle)?;
        }
        self.shapes.push(shape);
        Ok(true)
    }

    /// `XSControl_Reader::TransferRoots`: translates all roots; what was read before is forgotten. The number of those with a
    /// result.
    pub fn transfer_roots(&mut self) -> Result<usize> {
        self.shapes.clear();
        let mut nb = 0;
        for root in self.roots_for_transfer()?.to_vec() {
            nb += usize::from(self.transfer_entity(Some(root))?);
        }
        Ok(nb)
    }

    /// `Shape(1)` to `Shape(NbShapes())`.
    pub fn shapes(&self) -> &[Shape] {
        &self.shapes
    }

    /// `ClearShapes`.
    pub fn clear_shapes(&mut self) {
        self.shapes.clear();
    }

    /// `OneShape`: the shape, or a compound of all.
    pub fn one_shape(&self) -> Result<Shape> {
        if let [one] = &self.shapes[..] {
            return Ok(one.clone());
        }
        let all = Builder.make_compound();
        let mut some = false;
        for shape in self.shapes.iter().filter(|s| !s.is_null()) {
            Builder.add(&all, shape)?;
            some = true;
        }
        Ok(if some { all.into() } else { Shape::default() })
    }

    /// `STEPControl_Reader::FileUnits`: the names of the units in the file: of lengths, plane angles and solid angles.
    pub fn file_units(&mut self) -> Result<[Vec<String>; 3]> {
        let roots = self.roots_for_transfer()?.to_vec();
        let mut found: [Vec<String>; 3] = Default::default();
        if roots.is_empty() {
            return Ok(found);
        }
        let (model, graph) = (&self.ws.model, &self.ws.tp.graph);
        let representation = |sdr: Ref<ShapeDefinitionRepresentation>| model.get::<ShapeRepresentation>(model[sdr].used_representation);
        for root in roots {
            let sdr = match model.cast::<ProductDefinition>(root) {
                Some(pd) => graph
                    .sharings_of::<ProductDefinitionShape>(model, pd)
                    .flat_map(|pds| graph.sharings_of::<ShapeDefinitionRepresentation>(model, pds))
                    .find(|&sdr| representation(sdr).is_some()),
                None => model.cast(root),
            };
            if let Some(rep) = sdr.and_then(representation) {
                add_units(&mut found, find_units(model, rep.context_of_items));
            }
        }
        if found[0].is_empty() {
            for context in model.entities_of::<RepresentationContext>() {
                add_units(&mut found, find_units(model, Some(context)));
            }
        }
        Ok(found)
    }

    /// `SetSystemLengthUnit`: in millimetres; to be set between reading and translating.
    pub fn set_system_length_unit(&mut self, unit: f64) {
        self.ws.model.set_local_length_unit(unit);
    }

    /// `SystemLengthUnit`.
    pub fn system_length_unit(&self) -> f64 {
        self.ws.model.local_length_unit()
    }
}

/// Adds the names of units that are not there yet.
fn add_units(found: &mut [Vec<String>; 3], units: Option<Units>) {
    for (names, name) in found.iter_mut().zip(units.into_iter().flat_map(|u| u.names)) {
        if !names.contains(&name) {
            names.push(name);
        }
    }
}

/// `STEPControl_Reader::findUnits`. A unit that is not there has no name. `None`: there are none.
fn find_units(model: &StepModel, context: Handle<RepresentationContext>) -> Option<Units> {
    let mut found = None;
    for &unit in UnitContext::units(model, context)?.iter().flatten() {
        let (index, name, factor) = if let Some(converted) = model.get::<ConversionBasedUnit>(unit) {
            let factor = converted.conversion_factor;
            let classes = [LengthMeasureWithUnit::CLASS, PlaneAngleMeasureWithUnit::CLASS, SolidAngleMeasureWithUnit::CLASS];
            let Some(index) = classes.iter().position(|&c| model.is_kind(factor, c)) else { continue };
            let value = model.get::<MeasureWithUnit>(factor).and_then(|m| m.value_component);
            (index, converted.name.as_deref().unwrap_or_default().to_owned(), value.map_or(0., |v| model[v].real()))
        } else if let Some(si) = model.get::<SiUnit>(unit) {
            let classes = [SiUnitAndLengthUnit::CLASS, SiUnitAndPlaneAngleUnit::CLASS, SiUnitAndSolidAngleUnit::CLASS];
            let Some(index) = classes.iter().position(|&c| model.is_kind(unit, c)) else { continue };
            (index, si_name(si), si.prefix.map_or(1., UnitContext::convert_si_prefix))
        } else {
            continue;
        };
        let units = found.get_or_insert_with(Units::default);
        units.names[index] = name;
        units.factors[index] = factor;
    }
    found
}

/// `STEPControl_Reader.cxx getSiName`: `millimetre`.
fn si_name(unit: &SiUnit) -> String {
    let prefix = match unit.prefix {
        None => "",
        Some(SiPrefix::Exa) => "exa",
        Some(SiPrefix::Peta) => "peta",
        Some(SiPrefix::Tera) => "tera",
        Some(SiPrefix::Giga) => "giga",
        Some(SiPrefix::Mega) => "mega",
        Some(SiPrefix::Kilo) => "kilo",
        Some(SiPrefix::Hecto) => "hecto",
        Some(SiPrefix::Deca) => "deca",
        Some(SiPrefix::Deci) => "deci",
        Some(SiPrefix::Centi) => "centi",
        Some(SiPrefix::Milli) => "milli",
        Some(SiPrefix::Micro) => "micro",
        Some(SiPrefix::Nano) => "nano",
        Some(SiPrefix::Pico) => "pico",
        Some(SiPrefix::Femto) => "femto",
        Some(SiPrefix::Atto) => "atto",
    };
    let name = match unit.name {
        SiUnitName::Metre => "metre",
        SiUnitName::Radian => "radian",
        SiUnitName::Steradian => "steradian",
        _ => "",
    };
    format!("{prefix}{name}")
}

fn find_roots(model: &StepModel, graph: &Graph) -> Vec<Ref<Any>> {
    let p = &model.parameters;
    let mut roots = Vec::new();
    for entity in model.entities() {
        // Solids and shells that belong to nothing.
        if p.read_all_shapes {
            for class in [ManifoldSolidBrep::CLASS, ShellBasedSurfaceModel::CLASS] {
                if model.is_kind(entity, class) && graph.sharings(entity).is_empty() {
                    roots.push(entity);
                }
            }
        }
        if let Some(pd) = model.cast::<ProductDefinition>(entity) {
            if is_document(model, graph, pd) {
                continue;
            }
            if !is_component(model, graph, pd) && is_in_context(model, graph, pd) {
                roots.push(entity);
            }
        }
        if !p.read_product_mode {
            if model.cast(entity).is_some_and(|sdr| is_root_sdr(model, sdr))
                || model.cast(entity).is_some_and(|sr| is_root_representation(model, graph, sr))
            {
                roots.push(entity);
            }
        }
    }
    roots
}

/// Whether a product definition stands for a document.
fn is_document(model: &StepModel, graph: &Graph, pd: Ref<ProductDefinition>) -> bool {
    model.is_kind(pd, ProductDefinitionWithAssociatedDocuments::CLASS)
        && graph
            .shareds(model, pd)
            .into_iter()
            .filter(|&s| model.is_kind(s, ProductDefinitionFormation::CLASS))
            .any(|formation| graph.sharings(formation).iter().any(|&u| model.is_kind(u, DocumentProductEquivalence::CLASS)))
}

/// Whether a product is a component of another one.
fn is_component(model: &StepModel, graph: &Graph, pd: Ref<ProductDefinition>) -> bool {
    graph
        .sharings_of::<NextAssemblyUsageOccurrence>(model, pd)
        .any(|nauo| model.cast(model[nauo].related_product_definition) == Some(pd))
}

/// Whether a product is of the wanted context: `design`, `analysis`.
fn is_in_context(model: &StepModel, graph: &Graph, pd: Ref<ProductDefinition>) -> bool {
    let wanted = model.parameters.read_product_context;
    wanted == ProductContext::All
        || graph.shareds(model, pd).into_iter().filter_map(|s| model.get::<ProductDefinitionContext>(s)).all(|context| {
            [&context.life_cycle_stage, &context.name].iter().any(|n| n.as_deref().is_some_and(|n| n.eq_ignore_ascii_case(wanted.name())))
        })
}

/// Whether a shape belongs to no product.
fn is_root_sdr(model: &StepModel, sdr: Ref<ShapeDefinitionRepresentation>) -> bool {
    let Some(property) = model.get::<PropertyDefinition>(model[sdr].definition) else { return true };
    let is_product = |definition: CharacterizedDefinition| model.is_kind(definition, ProductDefinition::CLASS);
    let of_aspect = property.definition.to_any().and_then(|a| shape_of_aspect(model, a));
    !is_product(property.definition)
        && !of_aspect.is_some_and(|pds| is_product(model[pds].definition))
        && !model.is_kind(property.definition, NextAssemblyUsageOccurrence::CLASS)
        && model.is_kind(model[sdr].used_representation, ShapeRepresentation::CLASS)
}

/// Whether a representation belongs to no product and to no other representation.
fn is_root_representation(model: &StepModel, graph: &Graph, sr: Ref<ShapeRepresentation>) -> bool {
    let is_defined = |sr: Ref<ShapeRepresentation>| {
        graph.sharings(sr).iter().any(|&u| model.is_kind(u, ShapeDefinitionRepresentation::CLASS))
    };
    graph.sharings(sr).iter().all(|&user| {
        if model.is_kind(user, ShapeDefinitionRepresentation::CLASS) {
            return false;
        }
        if let Some(relation) = model.get::<RepresentationRelationship>(user) {
            let first = model.cast::<ShapeRepresentation>(relation.rep1);
            let other = if first == Some(sr) { model.cast(relation.rep2) } else { first };
            if other.is_some_and(is_defined) {
                return false;
            }
        }
        // Somebody puts it into another representation.
        !model.is_kind(user, RepresentationMap::CLASS)
            || !graph
                .sharings_of::<MappedItem>(model, user)
                .any(|item| graph.sharings(item).iter().any(|&u| model.is_kind(u, ShapeRepresentation::CLASS)))
    })
}
