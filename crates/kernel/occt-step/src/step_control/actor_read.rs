// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_ActorRead`: translates a product, a link between products or a representation into a shape.
//!
//! The C++ has one name, `TransferEntity`, for each kind of entity; here the kind is in the name. `None`: no result.
//!
//! A binder that comes back is the one that is found in the process afterwards.

use std::collections::BTreeSet;

use crate::destep::{AngleUnit, AssemblyLevel, ShapeRepr, Tessellated};
use crate::entities::header_section::FileName;
use crate::entities::step_basic::{ProductDefinition, ProductDefinitionRelationship};
use crate::entities::step_geom::{self as sg, Axis2Placement3d, GeometricRepresentationItem};
use crate::entities::step_repr::*;
use crate::entities::step_shape::{self as ss, ContextDependentShapeRepresentation, FaceSurface, ShapeRepresentation};
use crate::entities::step_visual as sv;
use crate::entities::{Any, EntityClass, Handle, Ref, ToAny};
use crate::error::{OrNull, Result, StepError};
use crate::interface::Graph;
use crate::step_construct::{Assembly, UnitContext};
use crate::step_data::{StepFactors, StepModel, UndefinedEntity, UndefinedParam};
use crate::step_to_geom::{caught, make_axis2_placement, make_transformation3d};
use crate::step_to_topods::make_transformed::transform;
use crate::step_to_topods::translate_face::translate_face_surface;
use crate::step_to_topods::{builder, NmTool, Tool};
use super::other_side::{self, When};
use crate::transfer::{Binder, ShapeOperations, ShapeProcessor, Sides, TransientProcess};
use occt_check::shell::ShellCheck;
use occt_check::Status;
use occt_geom::{Plane, Surface};
use occt_gp::{precision, Ax3, Dir, Pnt, Trsf, TrsfForm};
use occt_shapeanalysis::prelude::{as_shell, TIter};
use occt_topo::{
    top_exp, Builder, Compound, Explorer, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape,
    Location, Orientation, Shape, ShapeEnum, Shell,
};

/// How many products and representations may lie in each other. OCCT follows a file until it has no stack left.
const DEEPEST: usize = 200;

/// How many instances of shapes the items of a representation may be, beside the entities of the file. A representation that
/// holds the next one twice, 40 deep, is 2^40 of them, and OCCT visits each.
const MOST_IN_ITEMS: usize = 100_000;

/// How many those of a product may be. They are not visited here, but whoever asks for the faces of the shape visits them.
const MOST_IN_PRODUCTS: usize = 10_000_000;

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
    /// What is being translated, the outermost first.
    open: Vec<Ref<Any>>,
    /// Representations that gave no shape.
    without_result: BTreeSet<Ref<Any>>,
    /// How many bodies are in a compound, each counted as often as it is there.
    nb_instances: IndexedDataMapOfShape<usize>,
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
            open: Vec::new(),
            without_result: BTreeSet::new(),
            nb_instances: IndexedDataMapOfShape::default(),
        }
    }
}

/// The shape of a binder, if there is one that is not null (`TransferBRep::ShapeResult`).
fn shape_of(binder: Option<&Binder>) -> Option<Shape> {
    binder?.shape_result().filter(|s| !s.is_null()).cloned()
}

/// `TP->Bind(start, shbinder)`, and the binder with the messages it got there. Without a shape nothing is kept.
fn keep<T>(tp: &mut TransientProcess, start: Ref<T>, shape: Option<Shape>) -> Result<Option<Binder>> {
    let Some(shape) = shape else { return Ok(None) };
    tp.bind(start, Binder::shape(shape))?;
    Ok(tp.find(start).cloned())
}

/// Where an occurrence of a product gets its shape.
pub(crate) struct ShapeSource {
    link: Ref<ShapeRepresentationRelationship>,
    /// The representation on the side of the part. It can hold the shape itself.
    rep: Ref<Representation>,
    /// `CheckSRRReversesNAUO`.
    is_reversed: bool,
    /// The product that has the representation of the occurrence.
    pub product: Handle<ProductDefinition>,
    /// The last relationship apart from those that place occurrences. It counts where the product gives no shape.
    pub relationship: Handle<ShapeRepresentationRelationship>,
}

impl ShapeSource {
    pub fn of(model: &StepModel, graph: &Graph, cdsr: Ref<ContextDependentShapeRepresentation>) -> Option<Self> {
        let link = model[cdsr].representation_relation?;
        let is_reversed = Assembly::check_srr_reverses_nauo(model, graph, cdsr);
        let rep = if is_reversed { model[link].rep2 } else { model[link].rep1 }?;
        let (mut product, mut relationship) = (None, None);
        for &user in graph.sharings(rep) {
            if let Some(sdr) = model.get::<ss::ShapeDefinitionRepresentation>(user) {
                let Some(pds) = model.cast::<ProductDefinitionShape>(sdr.definition) else { continue };
                product = product.or_else(|| graph.shareds(model, pds).into_iter().find_map(|s| model.cast(s)));
            } else if let Some(found) = model.cast(user) {
                if !graph.sharings(found).iter().any(|&r| model.is_kind(r, ContextDependentShapeRepresentation::CLASS)) {
                    relationship = Some(found);
                }
            }
        }
        Some(Self { link, rep, is_reversed, product, relationship })
    }
}

impl ActorRead {
    /// Begins with another file. How shapes are healed stays.
    pub fn forget(&mut self) {
        let healing = std::mem::take(&mut self.healing);
        *self = Self { healing, operations: self.operations, ..Self::default() };
    }

    /// `STEPControl_ActorRead::Recognize`: whether this actor translates an entity.
    pub fn recognize(model: &StepModel, start: impl ToAny) -> bool {
        let Some(start) = start.to_any() else { return false };
        let is = |class| model.is_kind(start, class);
        if is(ProductDefinition::CLASS) || is(NextAssemblyUsageOccurrence::CLASS) {
            return true;
        }
        if !model.parameters.read_product_mode && is(ss::ShapeDefinitionRepresentation::CLASS) {
            return true;
        }
        if let Some(sr) = model.get::<ShapeRepresentation>(start) {
            return sr.items.iter().any(|&i| Self::recognize(model, i));
        }
        let shapes = [
            ss::ManifoldSolidBrep::CLASS,
            ss::ShellBasedSurfaceModel::CLASS,
            ss::GeometricSet::CLASS,
            MappedItem::CLASS,
            FaceSurface::CLASS,
            ss::EdgeBasedWireframeModel::CLASS,
            ss::FaceBasedSurfaceModel::CLASS,
        ];
        let tessellated = [
            sv::TessellatedFace::CLASS,
            sv::TessellatedSurfaceSet::CLASS,
            sv::TessellatedShell::CLASS,
            sv::TessellatedSolid::CLASS,
        ];
        if shapes.into_iter().any(is)
            || (model.parameters.read_tessellated != Tessellated::Off && tessellated.into_iter().any(is))
        {
            return true;
        }
        if let Some(srr) = model.get::<ShapeRepresentationRelationship>(start) {
            return Self::recognize(model, srr.rep1) || Self::recognize(model, srr.rep2);
        }
        is(ContextDependentShapeRepresentation::CLASS)
    }

    /// `TP->Transferring(start)`: the result that is there, or the one that this actor makes.
    pub fn transferring(&mut self, model: &StepModel, start: Ref<Any>, tp: &mut TransientProcess) -> Result<Option<Binder>> {
        tp.transferring(start, |tp| if Self::recognize(model, start) { self.transfer(model, start, tp) } else { Ok(None) })
    }

    /// `STEPControl_ActorRead::Transfer`: translates a root of the file.
    pub fn transfer(&mut self, model: &StepModel, start: Ref<Any>, tp: &mut TransientProcess) -> Result<Option<Binder>> {
        let factors = StepFactors { cascade_unit: model.local_length_unit(), ..StepFactors::default() };
        for name in model.header().iter().filter_map(|&e| model.get::<FileName>(e)) {
            if name.preprocessor_version.as_deref().is_some_and(|v| v.contains("I-DEAS")) {
                self.nm_tool.ideas_case = true;
            }
        }
        self.transfer_shape(model, start, tp, &factors, true, model.parameters.read_root_transformation)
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
        if !model.parameters.read_product_mode && model.is_kind(start, ss::ShapeDefinitionRepresentation::CLASS) {
            self.old_way(model, start, tp)
        } else if let Some(pd) = model.cast(start) {
            self.transfer_product_definition(model, pd, tp, factors, use_trsf)
        } else if let Some(nauo) = model.cast(start) {
            self.transfer_nauo(model, nauo, tp, factors)
        } else if let Some(sr) = model.cast(start) {
            Ok(self.transfer_shape_representation(model, sr, tp, factors, false)?.0)
        } else if let Some(cdsr) = model.cast(start) {
            self.transfer_cdsr(model, cdsr, tp, factors)
        } else if let Some(srr) = model.cast(start) {
            self.transfer_srr(model, srr, tp, factors, 0, false)
        } else if let Some(item) = model.cast(start) {
            self.transfer_geometric_item(model, item, tp, factors, is_manifold)
        } else if let Some(item) = model.cast(start) {
            self.transfer_mapped_item(model, item, tp, factors)
        } else if let Some(face) = model.cast(start) {
            self.transfer_face_surface(model, face, tp, factors)
        } else {
            Ok(None)
        }
    }

    /// Counts what a shape expands to; an error if that is far more than what the file holds.
    fn count_instances(&mut self, model: &StepModel, shape: &Shape, most: usize) -> Result<usize> {
        if shape.is_null() || shape.shape_type() != ShapeEnum::Compound {
            return Ok(1);
        }
        let key = shape.located(Location::default()).oriented(Orientation::Forward);
        if let Some(&known) = self.nb_instances.seek(&key) {
            return Ok(known);
        }
        let mut nb = 1;
        for sub in TIter::of(shape) {
            nb += self.count_instances(model, &sub, most)?;
            if nb > most + model.nb_entities() as usize {
                return Err(StepError::Limit(format!("more than {most} instances of the shapes in the file")));
            }
        }
        self.nb_instances.add(&key, nb);
        Ok(nb)
    }

    /// Notes what is being translated, and undoes it after `work`. An entity that lies in itself is left out.
    fn within<T, R>(
        &mut self,
        start: Ref<T>,
        tp: &mut TransientProcess,
        nothing: R,
        work: impl FnOnce(&mut Self, &mut TransientProcess) -> Result<R>,
    ) -> Result<R> {
        if self.open.contains(&start.any()) {
            tp.add_fail(start, "The entity lies in itself, left out");
            return Ok(nothing);
        }
        if self.open.len() >= DEEPEST {
            return Err(StepError::Limit(format!("more than {DEEPEST} products or representations lie in each other")));
        }
        self.open.push(start.any());
        let done = work(self, tp);
        self.open.pop();
        done
    }

    /// `STEPControl_ActorRead::PrepareUnits`: finds the units and the precision of a representation. Units of no size, with
    /// which OCCT makes everything one point, are an error.
    pub fn prepare_units(
        &mut self,
        model: &StepModel,
        rep: Handle<Representation>,
        tp: &mut TransientProcess,
        factors: &mut StepFactors,
    ) -> Result<()> {
        self.sr_context = rep;
        let Some(rep) = rep else {
            self.reset_units(model, factors);
            return Ok(());
        };
        let Some(context) = model[rep].context_of_items else {
            tp.add_warning(rep, "Bad RepresentationContext, default unit taken");
            self.reset_units(model, factors);
            return Ok(());
        };
        let p = &model.parameters;
        let mut unit = UnitContext::default();
        if let Some(units) = UnitContext::units(model, Some(context)) {
            // A unit without a conversion factor is one that cannot be read.
            let status = unit.compute_factors(model, Some(units), factors).unwrap_or(-1);
            let angle = match p.angle_unit {
                AngleUnit::File => unit.plane_angle_factor,
                AngleUnit::Rad => 1.,
                AngleUnit::Deg => std::f64::consts::PI / 180.,
            };
            for (what, factor) in [("length", unit.length_factor), ("angle", angle)] {
                if factor.is_nan() || factor <= 0. || precision::is_infinite(factor) {
                    return Err(StepError::raised(format!("the unit of {what} in the file is {factor} of ours")));
                }
            }
            factors.initialize(unit.length_factor, angle, unit.solid_angle_factor);
            if status != 0 {
                tp.add_warning(context, UnitContext::status_message(status));
            }
        }
        if let Some(uncertainties) = UnitContext::uncertainties(model, Some(context)) {
            let status = unit.compute_tolerance(model, Some(uncertainties));
            if status != 0 {
                tp.add_warning(context, UnitContext::status_message(status));
            }
        }
        self.precision = if p.read_precision_user {
            p.read_precision_val
        } else if unit.has_uncertainty {
            unit.uncertainty * unit.length_factor
        } else {
            tp.add_warning(context, "No Length Uncertainty, value of read.precision.val is taken");
            p.read_precision_val
        };
        self.max_tol = largest(self.precision, p.read_max_precision_val);
        Ok(())
    }

    /// `STEPControl_ActorRead::ResetUnits`.
    pub fn reset_units(&mut self, model: &StepModel, factors: &mut StepFactors) {
        factors.initialize(1., 1., 1.);
        self.precision = model.parameters.read_precision_val;
        self.max_tol = largest(self.precision, model.parameters.read_max_precision_val);
    }

    /// `STEPControl_ActorRead::ComputeTransformation`: the transformation from one placement to another one, each in the
    /// units of its representation. `None`: there is none to be made.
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
        let (Some(mut org), Some(mut trg)) = (origin, target) else { return Ok(None) };
        let holds = |rep: Handle<Representation>, a: Ref<Axis2Placement3d>| {
            rep.is_some_and(|r| model[r].items.iter().flatten().any(|i| i.any() == a.any()))
        };
        let is_ok = [holds(orig_context, org), holds(targ_context, trg)];
        if is_ok != [true, true] {
            let is_swapped = |rep, a, other| a != other && holds(rep, a);
            if is_swapped(targ_context, org, trg) && is_swapped(orig_context, trg, org) {
                std::mem::swap(&mut org, &mut trg);
                tp.add_warning(org, "Axis placements are swapped in SRRWT; corrected");
            } else {
                let wrong = if is_ok[0] { trg } else { org };
                tp.add_warning(wrong, "Axis placement used by SRRWT does not belong to corresponding representation");
            }
        }

        let old = self.sr_context;
        let mut local = *factors;
        if orig_context != old {
            self.prepare_units(model, orig_context, tp, &mut local)?;
        }
        let from = make_axis2_placement(model, org, &local);
        if targ_context != orig_context {
            self.prepare_units(model, targ_context, tp, &mut local)?;
        }
        let to = make_axis2_placement(model, trg, &local);
        if old != targ_context {
            self.prepare_units(model, old, tp, &mut local)?;
        }
        let (Some(from), Some(to)) = (from?, to?) else {
            // OCCT does not survive this.
            tp.add_warning(org, "Axis placement cannot be read, transformation ignored");
            return Ok(None);
        };
        let mut trsf = Trsf::new();
        trsf.set_transformation(&Ax3::from_ax2(&to), &Ax3::from_ax2(&from));
        Ok(Some(trsf).filter(|t| t.form() != TrsfForm::Identity))
    }

    /// `STEPControl_ActorRead::ComputeSRRWT`: the transformation of a relationship. `None`: there is none.
    pub fn compute_srrwt(
        &mut self,
        model: &StepModel,
        srr: Ref<RepresentationRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Trsf>> {
        let Some(srwt) = model.get::<ShapeRepresentationRelationshipWithTransformation>(srr) else { return Ok(None) };
        let (rep1, rep2) = (model[srr].rep1, model[srr].rep2);
        let operator = srwt.transformation_operator;
        if let Some(operator) = model.cast::<sg::CartesianTransformationOperator3d>(operator) {
            let mut local = *factors;
            let old = self.sr_context;
            if rep2 != old {
                self.prepare_units(model, rep2, tp, &mut local)?;
            }
            let made = make_transformation3d(model, operator, &local);
            if rep2 != old {
                self.prepare_units(model, old, tp, &mut local)?;
            }
            return Ok(made?.filter(|t| t.form() != TrsfForm::Identity));
        }
        let Some(item) = model.get::<ItemDefinedTransformation>(operator) else { return Ok(None) };
        let (ax1, ax2) = (model.cast(item.transform_item1), model.cast(item.transform_item2));
        self.compute_transformation(model, ax1, ax2, rep1, rep2, tp, factors)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepBasic_ProductDefinition)`: the components and the shapes of a product.
    fn transfer_product_definition(
        &mut self,
        model: &StepModel,
        pd: Ref<ProductDefinition>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        self.within(pd, tp, None, |actor, tp| actor.product_definition(model, pd, tp, factors, use_trsf))
    }

    fn product_definition(
        &mut self,
        model: &StepModel,
        pd: Ref<ProductDefinition>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        let (mut sdrs, mut nauos, mut sdrs_aspect) = (Vec::new(), Vec::new(), Vec::new());
        let graph = tp.graph.clone();
        for &user in graph.sharings(pd) {
            if let Some(pds) = model.cast::<ProductDefinitionShape>(user) {
                get_sdr(model, pds, &mut sdrs, &mut nauos, &mut sdrs_aspect, tp);
            } else if let Some(nauo) = model.cast::<NextAssemblyUsageOccurrence>(user) {
                if relating(model, nauo) == Some(pd) {
                    nauos.push(nauo);
                }
            }
        }
        let p = &model.parameters;
        if !p.read_shape_aspect {
            sdrs_aspect.clear();
        }
        // Those that were found by way of a shape aspect come last.
        let nb_not_aspect = sdrs.len();
        sdrs.append(&mut sdrs_aspect);
        match p.read_assembly_level {
            AssemblyLevel::Structure => sdrs.clear(),
            AssemblyLevel::Assembly if !nauos.is_empty() => sdrs.clear(),
            AssemblyLevel::Shape => nauos.clear(),
            _ => {}
        }
        if sdrs.is_empty() && nauos.is_empty() {
            return Ok(None);
        }

        let all = Builder.make_compound();
        let mut last = Shape::default();
        let mut nb_components = 0;
        for nauo in nauos {
            let binder = if tp.is_bound(nauo) { tp.find(nauo).cloned() } else { self.transfer_nauo(model, nauo, tp, factors)? };
            if let Some(shape) = shape_of(binder.as_ref()) {
                self.count_instances(model, &shape, MOST_IN_PRODUCTS)?;
                self.add_flat(&all, &shape)?;
                last = shape;
                nb_components += 1;
            }
        }
        for (i, sdr) in sdrs.into_iter().enumerate() {
            let Some(rep) = model.cast::<ShapeRepresentation>(model[sdr].used_representation) else { continue };
            let is_aspect = i >= nb_not_aspect;
            let use_trsf = use_trsf && !is_aspect;
            let (binder, is_bound) = match tp.find(rep) {
                Some(found) => (Some(found.clone()), true),
                None => self.transfer_shape_representation(model, rep, tp, factors, use_trsf)?,
            };
            // A shape aspect that names a part of the shape.
            if is_aspect && is_bound {
                continue;
            }
            if let Some(shape) = shape_of(binder.as_ref()) {
                self.count_instances(model, &shape, MOST_IN_PRODUCTS)?;
                self.add_flat(&all, &shape)?;
                last = shape;
            }
            if p.read_relationship && !is_aspect {
                let related = self.transfer_related_srr(model, tp, Some(rep), use_trsf, p.read_constr_relation, factors, &all)?;
                if let Some(shape) = related {
                    last = shape;
                }
            }
        }
        let nb_shapes = all.nb_children() as i64 - nb_components;
        if nb_shapes > 0 && nb_components > 0 {
            tp.add_warning(pd, "Product has both sub-assemblies and directly assigned shape");
        }
        let is_single = nb_shapes == 1 && nb_components == 0;
        keep(tp, pd, Some(if is_single { last } else { all.into_shape() }))
    }

    /// Adds a shape to a compound; one that is not manifold without the compound around it.
    fn add_flat(&self, all: &Compound, shape: &Shape) -> Result<()> {
        if self.nm_detected && shape.shape_type() == ShapeEnum::Compound {
            for sub in TIter::of(shape) {
                Builder.add(all, &sub)?;
            }
            return Ok(());
        }
        Ok(Builder.add(all, shape)?)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_NextAssemblyUsageOccurrence)`: a component where it lies in the
    /// assembly.
    fn transfer_nauo(
        &mut self,
        model: &StepModel,
        nauo: Ref<NextAssemblyUsageOccurrence>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let graph = tp.graph.clone();
        let mut pd: Handle<ProductDefinition> = None;
        let mut srr: Handle<ShapeRepresentationRelationship> = None;
        let (mut trsf, mut is_reversed, mut rep) = (None, false, None);
        for &pds in graph.sharings(nauo).iter().filter(|&&u| model.is_kind(u, ProductDefinitionShape::CLASS)) {
            for cdsr in graph.sharings_of::<ContextDependentShapeRepresentation>(model, pds) {
                let Some(source) = ShapeSource::of(model, &graph, cdsr) else { continue };
                is_reversed = source.is_reversed;
                trsf = self.compute_srrwt(model, source.link.into(), tp, factors)?;
                rep = model.cast(source.rep);
                pd = pd.or(source.product);
                srr = source.relationship.or(srr);
            }
        }
        let mut result = None;
        if let Some(pd) = pd {
            let binder = match tp.find(pd) {
                Some(found) => Some(found.clone()),
                None => self.transfer_product_definition(model, pd, tp, factors, false)?,
            };
            result = shape_of(binder.as_ref());
        }
        if result.is_none() {
            let binder = match srr {
                Some(srr) if tp.is_bound(srr) => tp.find(srr).cloned(),
                Some(srr) => self.transfer_srr(model, srr, tp, factors, 0, false)?,
                None => self.representation(model, rep, tp, factors, false)?,
            };
            result = shape_of(binder.as_ref());
        }
        keep(tp, nauo, place(result, trsf.as_ref(), is_reversed)?)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepShape_ShapeRepresentation)`. With the result: whether some of its items
    /// were there before (`isBound`), or it is of no use for a shape.
    fn transfer_shape_representation(
        &mut self,
        model: &StepModel,
        sr: Ref<ShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<(Option<Binder>, bool)> {
        self.nm_detected = false;
        if !Self::recognize(model, sr) || self.without_result.contains(&sr.any()) {
            return Ok((None, true));
        }
        let made = self.within(sr, tp, (None, false), |actor, tp| actor.shape_representation(model, sr, tp, factors, use_trsf))?;
        if made.0.is_none() {
            self.without_result.insert(sr.any());
        }
        Ok(made)
    }

    fn shape_representation(
        &mut self,
        model: &StepModel,
        sr: Ref<ShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<(Option<Binder>, bool)> {
        let p = &model.parameters;
        let nb_tp_items = tp.process.nb_mapped();
        let old = self.sr_context;
        let mut local = *factors;
        self.prepare_units(model, Some(sr.into()), tp, &mut local)?;

        let is_nm_mode = p.read_nonmanifold;
        let mut is_manifold = true;
        if is_nm_mode
            && (model.is_kind(sr, ss::NonManifoldSurfaceShapeRepresentation::CLASS) || (self.nm_tool.ideas_case && p.read_ideas))
        {
            is_manifold = false;
            self.nm_detected = true;
        }
        self.nm_tool.clean_up();
        self.nm_tool.active = !is_manifold && is_nm_mode;

        let mut comp = Builder.make_compound();
        let (mut one, mut nb_shapes, mut is_bound) = (Shape::default(), 0, false);
        let mut trsf = Trsf::new();
        let mut in_compound = IndexedMapOfShape::new();
        for item in model[sr].items.iter().copied().flatten() {
            if use_trsf {
                if let Some(axes) = model.cast::<Axis2Placement3d>(item) {
                    // A placement that nothing but the representation uses moves it.
                    let is_used = tp.graph.sharings(item).iter().any(|&u| model.is_kind(u, ItemDefinedTransformation::CLASS));
                    if !is_used {
                        if let Some(target) = make_axis2_placement(model, axes, &local)? {
                            let origin = Ax3::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX)?;
                            let target = Ax3::from_ax2(&target);
                            let is_same = target.location().square_distance(origin.location()) < precision::square_confusion()
                                && target.direction().is_equal(origin.direction(), precision::angular())
                                && target.x_direction().is_equal(origin.x_direction(), precision::angular());
                            if !is_same {
                                trsf.set_transformation(&target, &origin);
                            }
                        }
                        continue;
                    }
                }
            }
            let binder = if tp.is_bound(item) {
                is_bound = true;
                tp.find(item).cloned()
            } else {
                self.transfer_shape(model, item.any(), tp, &local, is_manifold, false)?
            };
            let Some(shape) = shape_of(binder.as_ref()) else { continue };
            self.count_instances(model, &shape, MOST_IN_ITEMS)?;
            if !in_compound.contains(&shape) {
                in_compound.add(&shape);
                top_exp::map_shapes_all(&shape, &mut in_compound, false, false);
                Builder.add(&comp, &shape)?;
                nb_shapes += 1;
            }
            one = shape;
        }

        if !is_manifold {
            let (fixed, _) = self.heal(comp.as_shape(), sr, tp, nb_tp_items)?;
            if fixed.shape_type() == ShapeEnum::Compound {
                comp = Compound::from_shape_unchecked(fixed);
            } else {
                comp = Builder.make_compound();
                Builder.add(&comp, &fixed)?;
            }
            if self.nm_tool.ideas_case {
                comp = self.close_ideas_shells(&comp)?;
            }
            // Closed shells become solids.
            let solids = Builder.make_compound();
            for shell in Explorer::find(&comp, ShapeEnum::Shell) {
                if shell.closed() {
                    let solid = Builder.make_solid();
                    Builder.add(&solid, &shell)?;
                    Builder.add(&solids, &solid)?;
                } else {
                    Builder.add(&solids, &shell)?;
                }
            }
            comp = solids;
        }
        let mut result = match nb_shapes {
            0 => None,
            1 => Some(one),
            _ => Some(comp.into_shape()),
        };
        if let Some(result) = &mut result {
            transform(&trsf, result);
        }
        self.prepare_units(model, old, tp, &mut local)?;
        Ok((keep(tp, sr, result)?, is_bound))
    }

    /// Heals a shape with the precision of the representation, and puts the healed parts into the results of the entities
    /// from `first` on.
    fn heal<T>(&mut self, shape: &Shape, start: Ref<T>, tp: &mut TransientProcess, first: usize) -> Result<(Shape, ShapeProcessor)> {
        let mut healing = self.healing.clone();
        healing.parameters.tolerance3d = self.precision;
        healing.parameters.max_tolerance3d = self.max_tol;
        healing.by_sectors = tp.sides.surfaces_by_sectors();
        let healed = healing.process_shape(shape, self.operations)?;
        healing.merge_transfer_info(tp, first)?;
        for failed in &healing.failed {
            tp.add_warning(start, format!("The healing stopped at {failed}"));
        }
        Ok((healed, healing))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepShape_ContextDependentShapeRepresentation)`.
    fn transfer_cdsr(
        &mut self,
        model: &StepModel,
        cdsr: Ref<ContextDependentShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let Some(srr) = model[cdsr].representation_relation else { return Ok(None) };
        let is_reversed = Assembly::check_srr_reverses_nauo(model, &tp.graph, cdsr);
        let rep = model.cast::<ShapeRepresentation>(if is_reversed { model[srr].rep2 } else { model[srr].rep1 });
        if is_reversed {
            tp.add_warning(srr, "SRR reverses relation defined by NAUO; NAUO definition is taken");
        }
        let trsf = self.compute_srrwt(model, srr.into(), tp, factors)?;
        let binder = self.representation(model, rep, tp, factors, false)?;
        keep(tp, cdsr, place(shape_of(binder.as_ref()), trsf.as_ref(), is_reversed)?)
    }

    /// The result of a representation that is there, or a new one.
    fn representation(
        &mut self,
        model: &StepModel,
        rep: Handle<ShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        let Some(rep) = rep else { return Ok(None) };
        if tp.is_bound(rep) {
            return Ok(tp.find(rep).cloned());
        }
        Ok(self.transfer_shape_representation(model, rep, tp, factors, use_trsf)?.0)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_ShapeRepresentationRelationship)`. `nbrep`: which of the two
    /// representations is to be read, 0 for both.
    fn transfer_srr(
        &mut self,
        model: &StepModel,
        srr: Ref<ShapeRepresentationRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        nbrep: i32,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        let trsf = self.compute_srrwt(model, srr.into(), tp, factors)?;
        let all = Builder.make_compound();
        let mut shapes = Vec::new();
        for (i, rep) in [(1, model[srr].rep1), (2, model[srr].rep2)] {
            if nbrep != 0 && nbrep != i {
                continue;
            }
            let binder = self.representation(model, model.cast(rep), tp, factors, use_trsf)?;
            if let Some(shape) = shape_of(binder.as_ref()) {
                Builder.add(&all, &shape)?;
                shapes.push(shape);
            }
        }
        let result = if shapes.len() > 1 { Some(all.into_shape()) } else { shapes.pop() };
        keep(tp, srr, place(result, trsf.as_ref(), false)?)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_ConstructiveGeometryRepresentationRelationship)`: placements become
    /// planes.
    fn transfer_cgrr(
        &mut self,
        model: &StepModel,
        cgrr: Ref<ConstructiveGeometryRepresentationRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let old = self.sr_context;
        let mut local = *factors;
        let mut reset = false;
        let all = Builder.make_compound();
        for rep in [model[cgrr].rep1, model[cgrr].rep2] {
            let Some(rep) = model.cast::<ConstructiveGeometryRepresentation>(rep) else { continue };
            if self.has_other_units(model, rep.into()) {
                local = *factors;
                self.prepare_units(model, Some(rep.into()), tp, &mut local)?;
                reset = true;
            }
            for item in model[rep].items.iter().copied().flatten() {
                if let Some(axes) = model.cast::<Axis2Placement3d>(item) {
                    let Some(a) = make_axis2_placement(model, axes, &local)? else { continue };
                    let plane = Surface::Plane(Plane::new(Ax3::from_ax2(&a)));
                    let face = Builder.make_face(Some(std::sync::Arc::new(plane)), precision::confusion()).into_shape();
                    tp.bind(axes, Binder::shape(face.clone()))?;
                    Builder.add(&all, &face)?;
                } else {
                    let binder = self.transfer_shape(model, item.any(), tp, &local, true, false)?;
                    if let Some(shape) = shape_of(binder.as_ref()) {
                        Builder.add(&all, &shape)?;
                    }
                }
            }
        }
        self.sr_context = old;
        if old.is_none() || reset {
            self.prepare_units(model, old, tp, &mut local)?;
        }
        keep(tp, cgrr, Some(all.into_shape()))
    }

    /// Whether a representation is in another context than the one whose units are in use.
    fn has_other_units(&self, model: &StepModel, rep: Ref<Representation>) -> bool {
        self.sr_context.is_none_or(|used| model[rep].context_of_items != model[used].context_of_items)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_MechanicalDesignAndDraughtingRelationship)`.
    fn transfer_mdadr(
        &mut self,
        model: &StepModel,
        mdadr: Ref<MechanicalDesignAndDraughtingRelationship>,
        origin: Handle<ShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        // The caller has already added the design. A drawing on the other side contributes no shape.
        let link = &model[mdadr];
        let other = if link.rep1.to_any() == origin.to_any() { link.rep2 } else { link.rep1 };
        let binder = self.representation(model, model.cast(other), tp, factors, false)?;
        let Some(shape) = shape_of(binder.as_ref()) else { return Ok(None) };
        let all = Builder.make_compound();
        Builder.add(&all, &shape)?;
        keep(tp, mdadr, Some(all.into_shape()))
    }

    /// `STEPControl_ActorRead::OldWay`: for files whose products are not looked at (`ReadProductMode` off).
    fn old_way(&mut self, model: &StepModel, start: Ref<Any>, tp: &mut TransientProcess) -> Result<Option<Binder>> {
        let Some(sdr) = model.get::<ss::ShapeDefinitionRepresentation>(start) else { return Ok(None) };
        let Some(rep) = sdr.used_representation else { return Ok(None) };
        // One that only defines a shape aspect is left out, but only if its items are found elsewhere.
        if let Some(shape) = model.get::<PropertyDefinition>(sdr.definition).and_then(|pd| shape_of_aspect(model, pd.definition.to_any()?)) {
            if !is_need_representation(model, shape, rep, tp) {
                return Ok(None);
            }
        }
        let binder = match tp.find(rep) {
            Some(found) => Some(found.clone()),
            None => self.transferring(model, rep.any(), tp)?,
        };
        let all = Builder.make_compound();
        let (mut one, mut weight) = (Shape::default(), 0);
        // Something has to be there, or a ring of entities would go on for ever.
        let mut there = Binder::default();
        if let Some(shape) = shape_of(binder.as_ref()) {
            Builder.add(&all, &shape)?;
            there = Binder::shape(shape.clone());
            one = shape;
            weight += 1;
        }
        tp.process.bind(&start, there)?;
        for item in tp.graph.clone().shareds(model, start) {
            let class = model.class_of(item);
            if class != ContextDependentShapeRepresentation::CLASS && class != ShapeRepresentationRelationship::CLASS {
                continue;
            }
            let binder = if tp.is_bound(item) { tp.find(item).cloned() } else { self.transferring(model, item, tp)? };
            if let Some(shape) = shape_of(binder.as_ref()) {
                Builder.add(&all, &shape)?;
                one = shape;
                // A compound even for a single one, to keep the structure of an assembly.
                weight += 2;
            }
        }
        Ok(Some(Binder::shape(if weight == 1 { one } else { all.into_shape() })))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepGeom_GeometricRepresentationItem)`: a solid, a shell, a set of curves and
    /// surfaces, a triangulation. All but triangulations without surfaces are healed.
    fn transfer_geometric_item(
        &mut self,
        model: &StepModel,
        item: Ref<GeometricRepresentationItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        is_manifold: bool,
    ) -> Result<Option<Binder>> {
        let old = self.sr_context;
        let mut local = *factors;
        if old.is_none() {
            self.find_units(model, item, tp, &mut local)?;
        }
        let result = self.item_on_its_side(model, item, tp, &local, is_manifold);
        tp.sides = Sides::default();
        if old.is_none() && self.sr_context.is_some() {
            self.prepare_units(model, old, tp, &mut local)?;
        }
        keep(tp, item, result?.filter(|s| !s.is_null()))
    }

    /// Translates an item and heals it. If the body is not what the file says, because a face at a pole came to the other side
    /// of its border, it is done once more.
    fn item_on_its_side(
        &mut self,
        model: &StepModel,
        item: Ref<GeometricRepresentationItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        is_manifold: bool,
    ) -> Result<Option<Shape>> {
        let first = tp.process.nb_mapped();
        tp.sides = Sides::default();
        let (shape, judged) = self.healed_item(model, item, tp, factors, is_manifold)?;
        let Some(judged) = judged.filter(|j| !j.is_as_told()) else { return Ok(shape) };
        let others = judged.others(model, &tp.sides);
        let first_cost = judged.cost();
        let (mut least, mut last) = (first_cost, first_cost);
        // The best body, what was asked for, and what was noted about its parts.
        let (mut result, mut best, mut noted) = (shape, Sides::default(), tp.process.take_after(first));
        for (sides, when) in others {
            let is_worth_it = match when {
                When::Always => true,
                When::OthersDiffer => last != first_cost,
                When::OthersAreEmpty => last.is_empty,
            };
            if !is_worth_it {
                continue;
            }
            tp.sides.clone_from(&sides);
            let made = self.healed_item(model, item, tp, factors, is_manifold);
            let noted_now = tp.process.take_after(first);
            let Ok((Some(shape), Some(judged))) = made else { continue };
            last = judged.cost();
            if last < least {
                (least, result, best, noted) = (last, Some(shape), sides, noted_now);
            }
            if least == other_side::PERFECT {
                break;
            }
        }
        tp.process.put_back(noted);
        if !(best.turned.is_empty() && best.with_turned_border.is_empty()) {
            tp.add_warning(item, "The file says of a face that it is on the wrong side; corrected");
        }
        Ok(result)
    }

    /// Translates an item and heals it. With the shape: whether it is what the file says, if there is a question.
    fn healed_item(
        &mut self,
        model: &StepModel,
        item: Ref<GeometricRepresentationItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        is_manifold: bool,
    ) -> Result<(Option<Shape>, Option<other_side::Judged>)> {
        let first = tp.process.nb_mapped();
        let made = self.within(item, tp, None, |actor, tp| {
            caught_exception(actor.geometric_item(model, item, tp, factors, is_manifold), item, tp)
        })?;
        let shape = match made {
            Some((shape, has_geom)) if is_manifold && has_geom => shape,
            made => return Ok((made.map(|m| m.0), None)),
        };
        let told = if tp.sides.faces.is_empty() { Vec::new() } else { other_side::shells_of(&shape, self.precision) };
        let (healed, healing) = self.heal(&shape, item, tp, first)?;
        let judged = other_side::Judged::new(&healed, &told, healing.modified(), &tp.sides, self.precision);
        Ok((Some(healed), judged))
    }

    /// The units of an item that is in no representation that is being read: those of one that uses it.
    fn find_units<T>(&mut self, model: &StepModel, item: Ref<T>, tp: &mut TransientProcess, local: &mut StepFactors) -> Result<()> {
        match find_context(model, item.any(), tp) {
            Some(context) => self.prepare_units(model, Some(context), tp, local)?,
            None => {
                tp.add_warning(item, "Entity with no unit context; default units taken");
                self.reset_units(model, local);
            }
        }
        Ok(())
    }

    /// The shape of an item, and whether it has surfaces that could be read.
    fn geometric_item(
        &mut self,
        model: &StepModel,
        item: Ref<GeometricRepresentationItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        is_manifold: bool,
    ) -> Result<Option<(Shape, bool)>> {
        let (preci, max_tol) = (self.precision, self.max_tol);
        let only_without_brep = model.parameters.read_tessellated == Tessellated::OnNoBRep;
        let with_geom = |made: Option<Shape>| made.map(|s| (s, true));
        Ok(if let Some(b) = model.cast(item) {
            with_geom(builder::faceted_brep(model, b, tp, preci, factors)?)
        } else if let Some(b) = model.cast(item) {
            with_geom(builder::brep_with_voids(model, b, tp, preci, max_tol, factors)?)
        } else if let Some(b) = model.cast(item) {
            // OCCT asks for this one after the manifold solid that it is, too, and never sees its voids.
            with_geom(builder::faceted_brep_and_brep_with_voids(model, b, tp, preci, factors)?)
        } else if let Some(b) = model.cast(item) {
            with_geom(builder::manifold_solid_brep(model, b, tp, preci, max_tol, factors)?)
        } else if let Some(s) = model.cast(item) {
            with_geom(builder::shell_based_surface_model(model, s, tp, &mut self.nm_tool, preci, max_tol, factors)?)
        } else if [sg::CartesianPoint::CLASS, sg::Curve::CLASS, sg::Surface::CLASS].iter().any(|&c| model.is_kind(item, c)) {
            let element = ss::GeometricSetSelect(item.to_any());
            builder::geometric_set(model, None, &[element], self, is_manifold, tp, preci, factors)?;
            with_geom(tp.shape_result(item).filter(|s| !s.is_null()).cloned())
        } else if let Some(s) = model.cast::<ss::GeometricSet>(item) {
            with_geom(builder::geometric_set(model, Some(s), &model[s].elements, self, is_manifold, tp, preci, factors)?)
        } else if let Some(e) = model.cast(item) {
            with_geom(builder::edge_based_wireframe_model(model, e, tp, preci, max_tol, factors)?)
        } else if let Some(f) = model.cast(item) {
            with_geom(builder::face_based_surface_model(model, f, tp, preci, max_tol, factors)?)
        } else {
            let (made, has_geom) = if let Some(s) = model.cast(item) {
                builder::tessellated_solid(model, s, only_without_brep, tp, factors)?
            } else if let Some(s) = model.cast(item) {
                builder::tessellated_shell(model, s, only_without_brep, tp, factors)?
            } else if let Some(f) = model.cast(item) {
                builder::tessellated_face(model, f, only_without_brep, tp, factors)?
            } else if let Some(s) = model.cast(item) {
                builder::tessellated_surface_set(model, s, tp, factors)?
            } else {
                (None, true)
            };
            made.map(|s| (s, has_geom))
        })
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_MappedItem)`: a representation that is put somewhere else.
    fn transfer_mapped_item(
        &mut self,
        model: &StepModel,
        item: Ref<MappedItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let source = &model[model[item].mapping_source.or_null("the source of a mapped item")?];
        let rep = model.cast::<ShapeRepresentation>(source.mapped_representation);
        let binder = match rep.and_then(|r| tp.find(r)) {
            Some(found) => Some(found.clone()),
            None => match rep {
                Some(rep) => self.transfer_shape_representation(model, rep, tp, factors, false)?.0,
                None => None,
            },
        };
        let mut result = binder.and_then(|b| b.own_shape().cloned());
        if result.is_none() {
            tp.add_warning(item, "No Shape Produced");
        }
        if let Some(shape) = result.as_mut().filter(|s| !s.is_null()) {
            let target = model[item].mapping_target;
            let trsf = if let Some(operator) = model.cast(target) {
                make_transformation3d(model, operator, factors)?
            } else if let (Some(origin), Some(target)) = (model.cast(source.mapping_origin), model.cast(target)) {
                let context = self.sr_context;
                let rep = rep.map(Into::into);
                let made = self.compute_transformation(model, Some(origin), Some(target), rep, context, tp, factors)?;
                Some(made.unwrap_or_default())
            } else {
                None
            };
            match trsf {
                Some(trsf) => {
                    transform(&trsf, shape);
                }
                None => tp.add_warning(item, "Mapped Item, case not recognized, location ignored"),
            }
        }
        let all = Builder.make_compound();
        if let Some(shape) = result.as_ref().filter(|s| !s.is_null()) {
            Builder.add(&all, shape)?;
        }
        let p = &model.parameters;
        if p.read_relationship {
            let related = self.transfer_related_srr(model, tp, rep, false, p.read_constr_relation, factors, &all)?;
            match all.nb_children() {
                0 => {}
                1 => result = related.or(result),
                _ => result = Some(all.into_shape()),
            }
        }
        keep(tp, item, result)
    }

    /// `STEPControl_ActorRead::TransferEntity(StepShape_FaceSurface)`.
    fn transfer_face_surface(
        &mut self,
        model: &StepModel,
        face: Ref<FaceSurface>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let made = self.face_surface(model, face, tp, factors);
        caught_exception(made, face, tp)
    }

    fn face_surface(
        &mut self,
        model: &StepModel,
        face: Ref<FaceSurface>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let nb_tp_items = tp.process.nb_mapped();
        let (mut tool, mut nm_tool) = (Tool::default(), NmTool::default());
        translate_face_surface(model, face, &mut tool, &mut nm_tool, tp, self.precision, factors)?;
        let old = self.sr_context;
        let mut local = *factors;
        if old.is_none() {
            self.find_units(model, face, tp, &mut local)?;
        }
        let made = tp.find(face).and_then(Binder::own_shape).filter(|s| !s.is_null()).cloned();
        if let Some(shape) = &made {
            let (healed, _) = self.heal(shape, face, tp, nb_tp_items)?;
            if !healed.is_equal(shape) {
                let place = tp.process.map_index(&face.any());
                if let Some(binder) = tp.process.map_item_mut(place) {
                    binder.set_shape(healed)?;
                }
            }
        }
        if old.is_none() && self.sr_context.is_some() {
            self.prepare_units(model, old, tp, &mut local)?;
        }
        Ok(made.and_then(|_| tp.find(face).cloned()))
    }

    /// Closes the shells of a file of I-DEAS, which are all open, with the shells that lie apart.
    fn close_ideas_shells(&self, comp: &Compound) -> Result<Compound> {
        let closings = self.compute_ideas_closings(comp);
        let closed = Builder.make_compound();
        for (shell, with) in closings.iter() {
            Builder.add(&closed, self.close_ideas_shell(&as_shell(shell), with)?.as_shape())?;
        }
        for shell in Explorer::find(comp, ShapeEnum::Shell) {
            if !self.nm_tool.is_pure_nm_shell(&shell) && !closings.contains(&shell) {
                Builder.add(&closed, &shell)?;
            }
        }
        Ok(closed)
    }

    /// `STEPControl_ActorRead::closeIDEASShell`: the shell with the faces of others, if that closes it, without those that it
    /// does not take.
    fn close_ideas_shell(&self, shell: &Shell, closing_shells: &[Shape]) -> Result<Shell> {
        let result = Builder.make_shell();
        for face in Explorer::find(shell, ShapeEnum::Face) {
            Builder.add(&result, &face)?;
        }
        let mut closing = Vec::new();
        for face in closing_shells.iter().flat_map(|s| Explorer::find(s, ShapeEnum::Face)) {
            Builder.add(&result, &face)?;
            closing.push(face);
        }
        let is_closed = |s: &Shell| -> Result<bool> { Ok(ShellCheck::new(s).closed(false)? == Status::NoError) };
        if !is_closed(&result)? {
            return Ok(shell.clone());
        }
        result.set_closed(true);
        for face in closing {
            Builder.remove(&result, &face)?;
            if !is_closed(&result)? {
                Builder.add(&result, &face)?;
            }
        }
        Ok(result)
    }

    /// `STEPControl_ActorRead::computeIDEASClosings`: for each shell the others that may close it.
    fn compute_ideas_closings(&self, comp: &Compound) -> IndexedDataMapOfShapeListOfShape {
        let mut closings = IndexedDataMapOfShape::new();
        for a in Explorer::find(comp, ShapeEnum::Shell) {
            let with: Vec<Shape> = Explorer::find(comp, ShapeEnum::Shell)
                .filter(|b| !a.is_same(b) && self.nm_tool.is_suspected_as_closing(&a, b))
                .collect();
            if !with.is_empty() {
                closings.add(&a, with);
            }
        }
        closings
    }

    /// `STEPControl_ActorRead::TransferRelatedSRR`: adds the shapes that belong to a representation by way of relationships
    /// to `compound`, and gives back the last one.
    fn transfer_related_srr(
        &mut self,
        model: &StepModel,
        tp: &mut TransientProcess,
        rep: Handle<ShapeRepresentation>,
        use_trsf: bool,
        read_constructive_geom_rr: bool,
        factors: &StepFactors,
        compound: &Compound,
    ) -> Result<Option<Shape>> {
        let mut last = None;
        for &user in tp.graph.clone().sharings(rep) {
            // Classes derived from these are left out.
            let class = model.class_of(user);
            let binder = if class == ShapeRepresentationRelationship::CLASS {
                let Some(srr) = model.cast::<ShapeRepresentationRelationship>(user) else { continue };
                let other = if model[srr].rep1.to_any() == rep.to_any() { 2 } else { 1 };
                self.transfer_srr(model, srr, tp, factors, other, use_trsf)?
            } else if class == MechanicalDesignAndDraughtingRelationship::CLASS {
                let Some(mdadr) = model.cast(user) else { continue };
                self.transfer_mdadr(model, mdadr, rep, tp, factors)?
            } else if read_constructive_geom_rr && class == ConstructiveGeometryRepresentationRelationship::CLASS {
                let Some(cgrr) = model.cast(user) else { continue };
                self.transfer_cgrr(model, cgrr, tp, factors)?
            } else {
                None
            };
            if let Some(shape) = shape_of(binder.as_ref()) {
                Builder.add(compound, &shape)?;
                last = Some(shape);
            }
        }
        Ok(last)
    }
}

/// `std::max`: the first one if they cannot be compared.
fn largest(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// `catch (Standard_Failure const&)` round the translation of an entity: a message, and no result.
fn caught_exception<T, E>(made: Result<Option<T>>, entity: Ref<E>, tp: &mut TransientProcess) -> Result<Option<T>> {
    if let Err(e @ (StepError::Null(_) | StepError::Raised(_) | StepError::Kernel(..))) = &made {
        if !e.is_unported() {
            tp.add_fail(entity, format!("Exception is raised. Entity was not translated. ({e})"));
        }
    }
    match made {
        Err(e @ StepError::Limit(_)) => Err(e),
        made => caught(made),
    }
}

/// `ApplyTransformation`, against the direction of the relationship if that is reversed.
fn place(shape: Option<Shape>, trsf: Option<&Trsf>, is_reversed: bool) -> Result<Option<Shape>> {
    let (Some(mut shape), Some(trsf)) = (shape.clone(), trsf) else { return Ok(shape) };
    if is_reversed {
        transform(&trsf.inverted()?, &mut shape);
    } else {
        transform(trsf, &mut shape);
    }
    Ok(Some(shape))
}

/// The product that a link belongs to.
fn relating(model: &StepModel, nauo: Ref<NextAssemblyUsageOccurrence>) -> Handle<ProductDefinition> {
    let link: &ProductDefinitionRelationship = &model[nauo];
    model.cast(link.relating_product_definition)
}

/// `STEPControl_ActorRead.cxx FindContext`: the first representation that uses an entity, or uses one that uses it, and so on
/// up to ten times.
fn find_context(model: &StepModel, start: Ref<Any>, tp: &TransientProcess) -> Handle<Representation> {
    const LEVELS: u32 = 10;
    // An entity that was looked at from as far down gives nothing the second time.
    let mut seen = std::collections::BTreeMap::new();
    fn find(
        model: &StepModel,
        start: Ref<Any>,
        tp: &TransientProcess,
        level: u32,
        seen: &mut std::collections::BTreeMap<Ref<Any>, u32>,
    ) -> Handle<Representation> {
        if seen.get(&start).is_some_and(|&l| l >= level) {
            return None;
        }
        seen.insert(start, level);
        tp.graph.sharings(start).iter().find_map(|&user| {
            let found = model.cast(user);
            if found.is_some() || level == 0 {
                return found;
            }
            find(model, user, tp, level - 1, seen)
        })
    }
    find(model, start, tp, LEVELS, &mut seen)
}

/// `STEPControl_ActorRead.cxx FindShapeReprType`: the number that `read.step.shape.repr` has for a representation.
fn find_shape_repr_type(model: &StepModel, rep: Ref<Representation>) -> i32 {
    let classes = [
        ss::AdvancedBrepShapeRepresentation::CLASS,
        ss::ManifoldSurfaceShapeRepresentation::CLASS,
        ss::GeometricallyBoundedSurfaceShapeRepresentation::CLASS,
        ss::FacetedBrepShapeRepresentation::CLASS,
        ss::EdgeBasedWireframeShapeRepresentation::CLASS,
        ss::GeometricallyBoundedWireframeShapeRepresentation::CLASS,
    ];
    (2..).zip(classes).find(|&(_, c)| model.is_kind(rep, c)).map_or(8, |(n, _)| n)
}

/// The classes of `StepDimTol` are not read. These are shape aspects there; a datum feature is one, too, but does not count.
fn is_aspect_of_tolerances(model: &StepModel, entity: Ref<Any>) -> bool {
    const ASPECTS: [&str; 8] = [
        "DATUM",
        "COMMON_DATUM",
        "DATUM_TARGET",
        "PLACED_DATUM_TARGET_FEATURE",
        "DATUM_SYSTEM",
        "DATUM_REFERENCE_COMPARTMENT",
        "DATUM_REFERENCE_ELEMENT",
        "TOLERANCE_ZONE",
    ];
    model.get::<UndefinedEntity>(entity).is_some_and(|e| {
        let is = |name: &str| e.records.iter().any(|r| &*r.step_type == name);
        ASPECTS.into_iter().any(is) && !is("DATUM_FEATURE")
    })
}

/// `IsKind(STANDARD_TYPE(StepDimTol_GeometricTolerance))`.
fn is_geometric_tolerance(model: &StepModel, entity: Ref<Any>) -> bool {
    model.get::<UndefinedEntity>(entity).is_some_and(|e| {
        e.records.iter().any(|r| r.step_type.ends_with("_TOLERANCE") || r.step_type.starts_with("GEOMETRIC_TOLERANCE_WITH"))
    })
}

/// `STEPControl_ActorRead.cxx getListSDR`: the shapes of a shape aspect, which may be those of a hybrid model of AP203 before
/// 1998. One that tolerances use only names a part of a shape.
fn get_list_sdr(model: &StepModel, aspect: Ref<Any>, list: &mut Vec<Ref<ss::ShapeDefinitionRepresentation>>, tp: &TransientProcess) {
    let users = tp.graph.sharings(aspect);
    if users.iter().any(|&u| is_geometric_tolerance(model, u)) {
        return;
    }
    for &user in users.iter().filter(|&&u| model.is_kind(u, PropertyDefinition::CLASS)) {
        list.extend(tp.graph.sharings_of::<ss::ShapeDefinitionRepresentation>(model, user));
    }
}

/// `STEPControl_ActorRead.cxx getSDR`: the shapes and the components that belong to the shape of a product.
fn get_sdr(
    model: &StepModel,
    pds: Ref<ProductDefinitionShape>,
    list_sdr: &mut Vec<Ref<ss::ShapeDefinitionRepresentation>>,
    list_nauo: &mut Vec<Ref<NextAssemblyUsageOccurrence>>,
    list_sdr_aspect: &mut Vec<Ref<ss::ShapeDefinitionRepresentation>>,
    tp: &TransientProcess,
) {
    let wanted = model.parameters.read_shape_repr;
    let nb_before = list_sdr.len();
    let mut delta = 100;
    for &user in tp.graph.sharings(pds) {
        if let Some(sdr) = model.cast::<ss::ShapeDefinitionRepresentation>(user) {
            let Some(rep) = model[sdr].used_representation else { continue };
            if wanted == ShapeRepr::All {
                list_sdr.push(sdr);
                continue;
            }
            // Only representations of the wanted type, or else of the nearest one.
            let diff = (find_shape_repr_type(model, rep) - (wanted as i32 + 1)).abs();
            if diff < delta {
                list_sdr.truncate(nb_before);
                delta = diff;
            }
            if diff <= delta {
                list_sdr.push(sdr);
            }
        } else if model.is_kind(user, ShapeAspect::CLASS) || is_aspect_of_tolerances(model, user) {
            get_list_sdr(model, user, list_sdr_aspect, tp);
        } else if let Some(nauo) = model.cast::<NextAssemblyUsageOccurrence>(user) {
            if model.cast::<ProductDefinition>(model[pds].definition) == relating(model, nauo) {
                list_nauo.push(nauo);
            }
        }
    }
}

/// `OfShape` of a shape aspect, also of those that are not read. `None`: it is none, or belongs to nothing.
pub(super) fn shape_of_aspect(model: &StepModel, entity: Ref<Any>) -> Handle<ProductDefinitionShape> {
    if let Some(aspect) = model.get::<ShapeAspect>(entity) {
        return aspect.of_shape;
    }
    let record = model.get::<UndefinedEntity>(entity)?;
    let is_aspect = is_aspect_of_tolerances(model, entity) || record.records.iter().any(|r| &*r.step_type == "DATUM_FEATURE");
    let part = record.records.iter().find(|r| &*r.step_type == "SHAPE_ASPECT" || !record.is_complex())?;
    match part.params.get(2) {
        Some(UndefinedParam::Entity(shape)) if is_aspect => model.cast(*shape),
        _ => None,
    }
}

/// `STEPControl_ActorRead.cxx IsNeedRepresentation`: whether a representation of an aspect of `shape` has items that no other
/// representation of the product has.
fn is_need_representation(model: &StepModel, shape: Ref<ProductDefinitionShape>, rep: Ref<Representation>, tp: &TransientProcess) -> bool {
    let graph = &tp.graph;
    let mut is_needed = true;
    for sdr in graph.sharings_of::<ss::ShapeDefinitionRepresentation>(model, shape) {
        for used in graph.shareds(model, sdr) {
            let other = model.cast::<Representation>(used).or_else(|| {
                let srr = &model[model.cast::<ShapeRepresentationRelationship>(used)?];
                if model[sdr].used_representation == srr.rep1 { srr.rep2 } else { srr.rep1 }
            });
            let Some(other) = other else { continue };
            if model[rep].items.iter().all(|i| model[other].items.contains(i)) {
                is_needed = false;
            }
        }
    }
    is_needed
}
