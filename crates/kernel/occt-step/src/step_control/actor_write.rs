// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_ActorWrite` with `STEPCAFControl_ActorWrite`: translates a shape into a product, or an assembly into a tree
//! of them.
//!
//! `None`: no result. The shapes of a group (`shapeGroup`) are those that share faces and go into one representation.
//!
//! `start` is the shape as it came in first ([`FinderProcess::mapped`]): what stands for `TransferBRep_ShapeMapper` in C++. An
//! instance of a shape that is turned over is written like the first one.

use crate::destep::{AngleUnit, StepModelType, StepSchema, WriteAssembly, WritePrecision};
use crate::entities::step_geom::{Axis2Placement3d, GeometricRepresentationItem};
use crate::entities::step_repr::{RepresentationItem, RepresentationRelationship, ShapeRepresentationRelationship};
use crate::entities::step_shape::*;
use crate::entities::step_visual::{TessellatedItem, TessellatedShapeRepresentation};
use crate::entities::{text, Any, EntityClass, Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::geom_to_step::make_axis2_placement3d::make_axis2_placement3d_of_trsf;
use crate::geom_to_step::make_cartesian_transformation_operator::make_cartesian_transformation_operator;
use crate::step_construct::{Assembly, ContextTool, Part, Placing, UnitContext};
use crate::step_data::{StepFactors, StepModel};
use crate::topods_to_step::faceted_tool::check_topods_shape;
use crate::topods_to_step::make_brep_with_voids::make_brep_with_voids;
use crate::topods_to_step::make_faceted_brep::make_faceted_brep;
use crate::topods_to_step::make_faceted_brep_and_brep_with_voids::make_faceted_brep_and_brep_with_voids;
use crate::topods_to_step::make_geometric_curve_set::{curve_set, make_geometric_curve_set};
use crate::topods_to_step::make_manifold_solid_brep::{make_manifold_solid_brep, make_manifold_solid_brep_of_shell};
use crate::topods_to_step::make_shell_based_surface_model::*;
use crate::topods_to_step::make_step_vertex::make_step_vertex;
use crate::topods_to_step::{add_result, FacetedError, Tool};
use crate::transfer::{Binder, FinderProcess, ShapeOperations, ShapeProcessor};
use occt_geom::{Curve, Surface};
use occt_gp::{precision, Trsf};
use occt_shapeanalysis::shape_analysis::ShapeTolerance;
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator;
use occt_topo::{
    top_exp, topods, Builder, Explorer, IndexedDataMapOfShapeListOfShape, Location, MapOfShape, Shape, ShapeEnum,
};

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
    /// `Mode`: a hybrid is not known, and taken as it is.
    fn effective_mode(&self) -> StepModelType {
        match self.mode {
            StepModelType::Hybrid => StepModelType::AsIs,
            mode => mode,
        }
    }

    fn is_grouped(&self) -> bool {
        self.group_mode != WriteAssembly::Off
    }

    /// `STEPControl_ActorWrite::Recognize`: whether the kind of a shape can be written in this mode.
    pub fn recognize(&self, start: &Shape) -> Result<bool> {
        let mode = self.effective_mode();
        if mode == StepModelType::AsIs {
            return Ok(true);
        }
        let has = |find, avoid| Explorer::new(start, find, avoid).more();
        let kind = start.shape_type();
        let (solid, shell, face) = if kind == ShapeEnum::Compound {
            (
                has(ShapeEnum::Solid, ShapeEnum::Shape),
                has(ShapeEnum::Shell, ShapeEnum::Solid),
                has(ShapeEnum::Face, ShapeEnum::Shell),
            )
        } else {
            (kind == ShapeEnum::Solid, kind == ShapeEnum::Shell, kind == ShapeEnum::Face)
        };
        if kind != ShapeEnum::Compound && !(solid || shell || face) && mode != StepModelType::GeometricCurveSet {
            return Ok(false);
        }
        // Only planes and lines.
        if matches!(mode, StepModelType::FacetedBrep | StepModelType::FacetedBrepAndBrepWithVoids) {
            for face in Explorer::find(start, ShapeEnum::Face) {
                if !matches!(bt::surface(&topods::face(&face)?).0.as_deref(), Some(Surface::Plane(_))) {
                    return Ok(false);
                }
            }
            for edge in Explorer::find(start, ShapeEnum::Edge) {
                if !matches!(bt::curve(&topods::edge(&edge)?).0.as_deref(), Some(Curve::Line(_))) {
                    return Ok(false);
                }
            }
        }
        Ok(match mode {
            StepModelType::ManifoldSolidBrep => solid || shell,
            StepModelType::BrepWithVoids | StepModelType::FacetedBrep | StepModelType::FacetedBrepAndBrepWithVoids => solid,
            StepModelType::ShellBasedSurfaceModel => solid || shell || face,
            StepModelType::GeometricCurveSet => true,
            StepModelType::AsIs | StepModelType::Hybrid => false,
        })
    }

    /// `STEPControl_ActorWrite::Transfer`. The results are all that has to be put into the model.
    pub fn transfer(&mut self, model: &mut StepModel, start: &Shape, fp: &mut FinderProcess) -> Result<Option<Binder>> {
        self.context.set_model(model);
        self.context.add_apd(model, false);
        self.context.set_level(1);
        if !model.is_initialized_unit() {
            model.set_local_length_unit(model.local_length_unit());
        }
        let mut factors = StepFactors::default();
        let angle = match model.parameters.angle_unit {
            AngleUnit::File | AngleUnit::Rad => 1.,
            AngleUnit::Deg => std::f64::consts::PI / 180.,
        };
        factors.initialize(model.write_length_unit() / model.local_length_unit(), angle, 1.);

        let part = self.new_part(model)?;
        let sdr = part.sdr.or_null("the representation of a product")?;
        let shape = self.transfer_shape(model, start, sdr, fp, &factors, None, true)?;

        let mut result = Binder::transient(self.context.apd.or_null("the application protocol")?.any());
        for root in self.context.roots_for_part(&part)? {
            result.add_result(Binder::transient(root));
        }
        if let Some(shape) = shape {
            result.add_result(shape);
        }
        self.context.next_index();
        Ok(Some(result))
    }

    /// A product without a shape, named by its place in the tree.
    fn new_part(&self, model: &mut StepModel) -> Result<Part> {
        let apd = self.context.apd.or_null("the application protocol")?;
        let application = model[apd].application;
        Ok(Part::make_sdr(model, None, text(self.context.product_name()), application))
    }

    /// `STEPControl_ActorWrite::TransferShape`.
    #[allow(clippy::too_many_arguments)]
    pub fn transfer_shape(
        &mut self,
        model: &mut StepModel,
        start: &Shape,
        sdr0: Ref<ShapeDefinitionRepresentation>,
        fp: &mut FinderProcess,
        factors: &StepFactors,
        shape_group: Option<&[Shape]>,
        is_manifold: bool,
    ) -> Result<Option<Binder>> {
        let mode = self.effective_mode();
        let mut shape = start.clone();
        if shape.is_null() {
            return Ok(None);
        }
        // What was written before is written again, so that no two products share it.
        let former = fp.find(start).filter(|b| b.has_result()).cloned();
        if self.is_assembly(model, &mut shape) {
            return self.transfer_compound(model, start, sdr0, fp, factors);
        }

        let mut nm_result = None;
        if model.parameters.write_nonmanifold && !self.is_grouped() && shape.shape_type() == ShapeEnum::Compound {
            let parts = split_non_manifold(&shape, is_manifold)?;
            shape = parts.manifold;
            if !parts.items.is_empty() {
                let sdr = if parts.is_only_non_manifold {
                    sdr0
                } else {
                    self.new_part(model)?.sdr.or_null("the representation of a product")?
                };
                for item in &parts.items {
                    let item = fp.mapped(item);
                    self.transfer_shape(model, &item, sdr, fp, factors, Some(&parts.group), false)?;
                }
                let result = Binder::transient(sdr.any());
                if parts.is_only_non_manifold {
                    return Ok(Some(result));
                }
                nm_result = Some(result);
            }
        }

        let items_of = self.items_of(model, &mut shape)?;
        let shapes = match items_of {
            Items::Shapes(shapes) => shapes,
            Items::Solids(shapes) => {
                fp.add_warning(start, "NonManifold COMPSOLID was translated like a set of SOLIDs");
                if self.is_grouped() {
                    return self.transfer_compound(model, start, sdr0, fp, factors);
                }
                shapes
            }
            Items::Unfit => {
                fp.add_fail(start, "The Shape is not a SOLID, nor a SHELL, nor a FACE");
                return Ok(former);
            }
        };

        let tolerance = used_tolerance(model, self.tolerance, &shape)?;
        let mut items: Vec<Ref<GeometricRepresentationItem>> = vec![self.context.default_axis(model)?.into()];
        let mut as_what = mode;
        for part in &shapes {
            if mode == StepModelType::AsIs {
                as_what = match part.shape_type() {
                    ShapeEnum::Solid => StepModelType::ManifoldSolidBrep,
                    ShapeEnum::Shell | ShapeEnum::Face => StepModelType::ShellBasedSurfaceModel,
                    _ => StepModelType::GeometricCurveSet,
                };
            }
            let mut healing = self.healing.clone();
            healing.parameters.tolerance3d = tolerance;
            healing.parameters.max_tolerance3d = model.parameters.read_max_precision_val;
            let healed = if has_geometry(part) { healing.process_shape(part, self.operations)? } else { part.clone() };
            if !is_manifold {
                merge_info_for_nm(fp, &healing)?;
            }

            let made = match self.make_item(model, &healed, as_what, fp, factors)? {
                Ok(made) => made,
                Err(message) => {
                    fp.add_fail(start, "Error in Faceted Shape from TopoDS");
                    fp.add_fail(start, message);
                    return Ok(former);
                }
            };
            let note = |fp: &mut FinderProcess| healing.failed.iter().for_each(|m| fp.add_warning(part, m.clone()));
            if made.0.is_none() && made.1.is_none() {
                note(fp);
                continue;
            }
            for item in made.0.into_iter().chain(made.1.map(Into::into)) {
                items.push(item);
                add_result(fp, part, item)?;
            }
            healing.merge_transfer_info_written(fp)?;
            note(fp);
        }

        let nb_shapes = shapes.len();
        let Some((shape_rep, use_existing)) = self.new_representation(model, as_what, nb_shapes, shape_group, is_manifold, fp)
        else {
            return Ok(None);
        };
        let relations = self.fill_representation(model, shape_rep, use_existing, &items, nb_shapes, tolerance, factors)?;
        let context = UnitContext::make(model, tolerance, factors);
        let representation = &mut model[shape_rep].base;
        representation.context_of_items = Some(context.into());
        representation.name = text("");

        // A group that is not manifold has one representation for all its shapes.
        if use_existing {
            return Ok(fp.find(start).cloned());
        }
        model[sdr0].used_representation = Some(shape_rep.into());
        let mut result = Binder::transient(shape_rep.any());
        let there = fp.find(start).map(|b| b.results.clone());
        let is_bound = there.is_some();
        result.results.extend(there.into_iter().flatten());
        relations.into_iter().for_each(|r| result.add_result(Binder::transient(r)));
        if let Some(nm_result) = nm_result {
            result.add_result(nm_result);
        }
        if is_bound {
            fp.process.bind(start, result.clone())?;
        }
        Ok(Some(result))
    }

    /// The shapes of which each becomes an item of the representation. Single vertices are taken out of `shape` and come
    /// together in one compound.
    fn items_of(&self, model: &StepModel, shape: &mut Shape) -> Result<Items> {
        let mode = self.effective_mode();
        let explore = |s: &Shape, find, avoid| Explorer::new(s, find, avoid).collect::<Vec<_>>();
        let mut list = Vec::new();
        let mut only_vertices = false;
        if shape.shape_type() == ShapeEnum::Compound && !model.parameters.write_vertex_single {
            let mut vertices = Vec::new();
            only_vertices = separate_shape_to_solo_vertex(shape, &mut vertices);
            if !only_vertices {
                let rest = Builder.make_compound();
                for sub in Iterator::of(shape) {
                    let mut of_sub = Vec::new();
                    if separate_shape_to_solo_vertex(&sub, &mut of_sub) {
                        vertices.append(&mut of_sub);
                    } else {
                        Builder.add(&rest, &sub)?;
                    }
                }
                *shape = rest.into();
            }
            if !vertices.is_empty() {
                let all = Builder.make_compound();
                vertices.iter().try_for_each(|v| Builder.add(&all, v))?;
                list.push(all.into());
            }
        }
        match shape.shape_type() {
            ShapeEnum::Compound => {
                if mode != StepModelType::GeometricCurveSet {
                    list.extend(explore(shape, ShapeEnum::Solid, ShapeEnum::Shape));
                    list.extend(explore(shape, ShapeEnum::Shell, ShapeEnum::Solid));
                    list.extend(explore(shape, ShapeEnum::Face, ShapeEnum::Shell));
                } else if !only_vertices {
                    list.push(shape.clone());
                }
                if mode == StepModelType::AsIs {
                    list.extend(explore(shape, ShapeEnum::Wire, ShapeEnum::Face));
                    list.extend(explore(shape, ShapeEnum::Edge, ShapeEnum::Wire));
                }
            }
            ShapeEnum::Solid | ShapeEnum::Shell | ShapeEnum::Face => list.push(shape.clone()),
            ShapeEnum::CompSolid => {
                list.extend(explore(shape, ShapeEnum::Solid, ShapeEnum::Shape));
                return Ok(Items::Solids(list));
            }
            _ if mode != StepModelType::GeometricCurveSet && mode != StepModelType::AsIs => return Ok(Items::Unfit),
            _ => list.push(shape.clone()),
        }
        Ok(Items::Shapes(list))
    }

    /// The entity of one shape, and its triangles if they are written. The error says why a shape is not faceted.
    #[allow(clippy::type_complexity)]
    fn make_item(
        &self,
        model: &mut StepModel,
        shape: &Shape,
        as_what: StepModelType,
        fp: &mut FinderProcess,
        factors: &StepFactors,
    ) -> Result<std::result::Result<(Handle<GeometricRepresentationItem>, Handle<TessellatedItem>), &'static str>> {
        fn both<T: EntityClass>(made: (Handle<T>, Handle<TessellatedItem>)) -> (Handle<GeometricRepresentationItem>, Handle<TessellatedItem>)
        where
            Ref<GeometricRepresentationItem>: From<Ref<T>>,
        {
            (made.0.map(Into::into), made.1)
        }
        let kind = shape.shape_type();
        let mut made = (None, None);
        match as_what {
            StepModelType::ManifoldSolidBrep if kind == ShapeEnum::Solid => {
                let solid = topods::solid(shape)?;
                let nb_shells = Iterator::of(shape).filter(|s| s.shape_type() == ShapeEnum::Shell).count();
                if nb_shells > 1 {
                    made = both(make_brep_with_voids(model, &solid, fp, factors)?);
                }
                // One whose voids could not be written becomes a solid without them.
                if nb_shells == 1 || (nb_shells > 1 && made.0.is_none() && made.1.is_none()) {
                    made = both(make_manifold_solid_brep(model, &solid, fp, factors)?);
                }
            }
            StepModelType::ManifoldSolidBrep if kind == ShapeEnum::Shell => {
                made = both(make_manifold_solid_brep_of_shell(model, &topods::shell(shape)?, fp, factors)?);
            }
            StepModelType::BrepWithVoids if kind == ShapeEnum::Solid => {
                made = both(make_brep_with_voids(model, &topods::solid(shape)?, fp, factors)?);
            }
            StepModelType::FacetedBrep | StepModelType::FacetedBrepAndBrepWithVoids => {
                match check_topods_shape(shape)? {
                    Ok(()) => {}
                    Err(FacetedError::SurfaceNotPlane) => return Ok(Err("-- The TopoDS_Face is not plane")),
                    Err(FacetedError::PCurveNotLinear) => return Ok(Err("-- The Face contains non linear PCurves")),
                }
                if kind == ShapeEnum::Solid {
                    let solid = topods::solid(shape)?;
                    made = if as_what == StepModelType::FacetedBrep {
                        both(make_faceted_brep(model, &solid, fp, factors)?)
                    } else {
                        (make_faceted_brep_and_brep_with_voids(model, &solid, fp, factors)?.map(Into::into), None)
                    };
                }
            }
            StepModelType::ShellBasedSurfaceModel => match kind {
                ShapeEnum::Solid => made = both(make_shell_based_surface_model(model, &topods::solid(shape)?, fp, factors)?),
                ShapeEnum::Shell => made = both(make_shell_based_surface_model_of_shell(model, &topods::shell(shape)?, fp, factors)?),
                ShapeEnum::Face => made = both(make_shell_based_surface_model_of_face(model, &topods::face(shape)?, fp, factors)?),
                _ => {}
            },
            StepModelType::GeometricCurveSet => {
                if let Some(set) = make_geometric_curve_set(model, shape, factors)? {
                    made.0 = Some(set.into());
                } else if matches!(kind, ShapeEnum::Compound | ShapeEnum::Vertex) {
                    let mut elements = Vec::new();
                    for vertex in Explorer::find(shape, ShapeEnum::Vertex) {
                        elements.push(transfer_vertex(model, fp, &vertex, factors)?);
                    }
                    if !elements.is_empty() {
                        made.0 = Some(curve_set(model, elements).into());
                    }
                }
            }
            _ => {}
        }
        Ok(Ok(made))
    }

    /// The representation that fits the items, and whether it is there already and only gets one item more. `None`: no
    /// representation is made in this mode.
    fn new_representation(
        &self,
        model: &mut StepModel,
        as_what: StepModelType,
        nb_shapes: usize,
        shape_group: Option<&[Shape]>,
        is_manifold: bool,
        fp: &FinderProcess,
    ) -> Option<(Ref<ShapeRepresentation>, bool)> {
        let kind = match self.effective_mode() {
            StepModelType::AsIs if nb_shapes != 1 => return Some((model.make(ShapeRepresentation::default()), false)),
            StepModelType::AsIs => as_what,
            mode => mode,
        };
        let made = match kind {
            StepModelType::ManifoldSolidBrep => model.make(AdvancedBrepShapeRepresentation::default()).into(),
            StepModelType::FacetedBrep => model.make(FacetedBrepShapeRepresentation::default()).into(),
            StepModelType::ShellBasedSurfaceModel if is_manifold => {
                model.make(ManifoldSurfaceShapeRepresentation::default()).into()
            }
            StepModelType::ShellBasedSurfaceModel => {
                let (made, is_new) = nmssr_for_group(model, shape_group, fp);
                return Some((made.into(), !is_new));
            }
            StepModelType::GeometricCurveSet => {
                model.make(GeometricallyBoundedWireframeShapeRepresentation::default()).into()
            }
            _ => return None,
        };
        Some((made, false))
    }

    /// Puts the items into the representation. What comes back belongs to the product, too: a file of the schema AP203 gets
    /// a representation for each item, others one for the triangles.
    #[allow(clippy::too_many_arguments)]
    fn fill_representation(
        &mut self,
        model: &mut StepModel,
        shape_rep: Ref<ShapeRepresentation>,
        use_existing: bool,
        items: &[Ref<GeometricRepresentationItem>],
        nb_shapes: usize,
        tolerance: f64,
        factors: &StepFactors,
    ) -> Result<Vec<Ref<Any>>> {
        let mut relations = Vec::new();
        let list = |items: &[Ref<GeometricRepresentationItem>]| -> Vec<Handle<RepresentationItem>> {
            items.iter().map(|&i| Some(i.into())).collect()
        };
        if model.parameters.write_schema == StepSchema::Ap203 && nb_shapes > 1 {
            let mut rest = items;
            if let Some((axis, others)) = items.split_first().filter(|(&i, _)| model.is_kind(i, Axis2Placement3d::CLASS)) {
                model[shape_rep].items = list(std::slice::from_ref(axis));
                rest = others;
            }
            for &item in rest {
                let is = |class| model.is_kind(item, class);
                let of_item: Ref<ShapeRepresentation> = if is(ManifoldSolidBrep::CLASS) {
                    model.make(AdvancedBrepShapeRepresentation::default()).into()
                } else if is(ShellBasedSurfaceModel::CLASS) {
                    model.make(ManifoldSurfaceShapeRepresentation::default()).into()
                } else if is(GeometricCurveSet::CLASS) {
                    model.make(GeometricallyBoundedWireframeShapeRepresentation::default()).into()
                } else if is(TessellatedItem::CLASS) {
                    model.make(TessellatedShapeRepresentation::default()).into()
                } else {
                    model.make(ShapeRepresentation::default())
                };
                let axis = self.context.default_axis(model)?;
                let context = UnitContext::make(model, tolerance, factors);
                let representation = &mut model[of_item].base;
                representation.items = vec![Some(axis.into()), Some(item.into())];
                representation.context_of_items = Some(context.into());
                representation.name = text("");
                let base = RepresentationRelationship {
                    name: text(""),
                    description: text(""),
                    rep1: Some(of_item.into()),
                    rep2: Some(shape_rep.into()),
                };
                relations.push(model.make(ShapeRepresentationRelationship { base }).any());
            }
            return Ok(relations);
        }

        let is_tessellated = |i: &Ref<GeometricRepresentationItem>| model.is_kind(*i, TessellatedItem::CLASS);
        let tessellated: Vec<_> = items.iter().copied().filter(is_tessellated).collect();
        if !tessellated.is_empty() {
            let context = UnitContext::make(model, tolerance, factors);
            let mut entity = TessellatedShapeRepresentation::default();
            entity.items = list(&tessellated);
            entity.context_of_items = Some(context.into());
            entity.name = text("");
            relations.push(model.make(entity).any());
        }
        if use_existing {
            model[shape_rep].items.extend(items.last().map(|&i| Some(i.into())));
        } else {
            model[shape_rep].items = list(items);
        }
        Ok(relations)
    }

    /// `STEPControl_ActorWrite::TransferCompound`: writes an assembly.
    pub fn transfer_compound(
        &mut self,
        model: &mut StepModel,
        start: &Shape,
        sdr0: Ref<ShapeDefinitionRepresentation>,
        fp: &mut FinderProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        let is_manifold = !model.parameters.write_nonmanifold || is_manifold_shape(start)?;
        let mut components = Vec::new();
        let mut group = Vec::new();
        let free_vertices = Builder.make_compound();
        for sub in Iterator::of(start) {
            match sub.shape_type() {
                ShapeEnum::Vertex if !model.parameters.write_vertex_single => Builder.add(&free_vertices, &sub)?,
                ShapeEnum::Solid if !is_manifold => push_shells(&sub, &mut components, &mut group),
                kind => {
                    if !is_manifold && matches!(kind, ShapeEnum::Shell | ShapeEnum::Face) {
                        group.push(sub.clone());
                    }
                    components.push(sub);
                }
            }
        }
        if free_vertices.nb_children() > 0 {
            components.push(free_vertices.into());
        }

        let shape_rep = match model.cast::<ShapeRepresentation>(model[sdr0].used_representation) {
            Some(there) => there,
            None => {
                let made = model.make(ShapeRepresentation::default());
                model[sdr0].used_representation = Some(made.into());
                made
            }
        };
        // Whoever looks for the product of the assembly is to find it before those of the components.
        let mut result = Binder::transient(sdr0.any());
        result.add_result(Binder::transient(shape_rep.any()));

        let mut items: Vec<Handle<RepresentationItem>> = vec![Some(self.context.default_axis(model)?.into())];
        self.context.next_level();
        for component in &components {
            let component = fp.mapped(component);
            let mut placement = None;
            let made = self.transfer_sub_shape(model, &component, sdr0, &mut placement, fp, factors, Some(&group), is_manifold)?;
            items.extend(placement.map(|p| Some(p.into())));
            for entity in made.iter().flat_map(Binder::transients) {
                result.add_result(Binder::transient(entity));
            }
        }
        self.context.prev_level();

        let tolerance = used_tolerance(model, self.tolerance, start)?;
        let context = UnitContext::make(model, tolerance, factors);
        let representation = &mut model[shape_rep].base;
        representation.items = items;
        representation.context_of_items = Some(context.into());
        representation.name = text("");
        Ok(Some(result))
    }

    /// `STEPControl_ActorWrite::TransferSubShape`: writes a component. `placement`: where it lies in the assembly.
    #[allow(clippy::too_many_arguments)]
    pub fn transfer_sub_shape(
        &mut self,
        model: &mut StepModel,
        start: &Shape,
        sdr0: Ref<ShapeDefinitionRepresentation>,
        placement: &mut Handle<GeometricRepresentationItem>,
        fp: &mut FinderProcess,
        factors: &StepFactors,
        shape_group: Option<&[Shape]>,
        is_manifold: bool,
    ) -> Result<Option<Binder>> {
        // A component is written once, at its origin. The place of each instance goes into its link.
        let mut at_origin = start.clone();
        let mut loc = Trsf::default();
        let is_located = self.is_grouped() && !start.location().is_identity();
        if self.is_grouped() {
            loc = *start.location().transformation();
            at_origin = fp.mapped(&start.located(Location::default()));
        }

        let there = fp.find_typed::<ShapeDefinitionRepresentation>(model, &at_origin);
        let part = match there {
            Some(sdr) => Part::read_sdr(Some(sdr)),
            None => self.new_part(model)?,
        };
        let sdr = part.sdr.or_null("the representation of a product")?;
        let mut of_shape = None;
        if there.is_none() {
            let made = self.transfer_shape(model, &at_origin, sdr, fp, factors, shape_group, is_manifold)?;
            let Some(mut made) = made.filter(|_| model[sdr].used_representation.is_some()) else { return Ok(None) };
            // An assembly does not note its result itself.
            if let Some(old) = fp.find(&at_origin).filter(|old| !made.results.ends_with(&old.results)) {
                made.results.extend(old.results.iter().cloned());
            }
            of_shape = Some(made);
        }

        let scale = loc.scale_factor();
        let writes_scale = model.parameters.write_scaling_trsf;
        if (scale - 1.).abs() > precision::confusion() {
            let text = if writes_scale {
                "The shape has a scaling factor, exported as cartesian_transformation_operator"
            } else {
                "The shape has a scaling factor, skipped"
            };
            fp.add_warning(start, text);
        }
        let placing = if (scale - 1.).abs() < precision::confusion() || !writes_scale {
            let place = make_axis2_placement3d_of_trsf(model, &loc, factors)?;
            *placement = Some(place.into());
            Placing::Axes(Some(self.context.default_axis(model)?), Some(place))
        } else {
            let operator = make_cartesian_transformation_operator(model, &loc, factors)?;
            *placement = Some(operator.into());
            Placing::Operator(Some(operator))
        };
        let mut link = Assembly::new(sdr, sdr0, placing);
        link.make_relationship(model, self.context.next_link())?;
        let mut roots = self.context.roots_for_assembly_link(&link)?;

        // The link of this instance comes before those of the components below it.
        let mut result = Binder::transient(sdr.any());
        if let Some(mut of_shape) = of_shape {
            roots.extend(self.context.roots_for_part(&part)?);
            for root in std::iter::once(sdr.any()).chain(roots.iter().copied()) {
                result.add_result(Binder::transient(root));
                of_shape.add_result(Binder::transient(root));
            }
            result.add_result(of_shape);
            fp.process.bind(&at_origin, result.clone())?;
        } else {
            for &root in &roots {
                result.add_result(Binder::transient(root));
                add_result(fp, &at_origin, root)?;
            }
        }
        self.context.next_index();

        // Each instance is known by its link.
        if is_located {
            roots.iter().try_for_each(|&root| add_result(fp, start, root))?;
        }
        Ok(Some(result))
    }

    /// `IsAssembly`, of this class and of `STEPCAFControl_ActorWrite`. The shape may be unpacked: a compound with one part
    /// becomes that part.
    pub fn is_assembly(&self, model: &StepModel, shape: &mut Shape) -> bool {
        if let Some(assemblies) = &self.assemblies {
            return assemblies.contains(shape);
        }
        loop {
            occt_parallel::tick();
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
}

/// What the parts of a representation are made of.
enum Items {
    Shapes(Vec<Shape>),
    /// Those of a compsolid.
    Solids(Vec<Shape>),
    /// The shape cannot be written in this mode.
    Unfit,
}

/// A compound in which some faces belong to more than two solids or shells, taken apart.
struct Parts {
    /// What is manifold.
    manifold: Shape,
    /// The shapes of the compound that is not, solids as their shells.
    items: Vec<Shape>,
    /// Those that share one representation.
    group: Vec<Shape>,
    /// The whole compound is not manifold.
    is_only_non_manifold: bool,
}

/// The first part of `TransferShape`. Only the last compound inside that is not manifold is taken as such.
fn split_non_manifold(shape: &Shape, is_manifold: bool) -> Result<Parts> {
    let manifold = Builder.make_compound();
    let mut non_manifold: Shape = Builder.make_compound().into();
    let is_only_non_manifold = !is_manifold_shape(shape)?;
    if is_only_non_manifold {
        non_manifold = shape.clone();
    } else {
        let mut compounds = vec![shape.clone()];
        let mut next = 0;
        while let Some(parent) = compounds.get(next).cloned() {
            occt_parallel::tick();
            next += 1;
            for sub in Iterator::of(&parent) {
                if sub.shape_type() != ShapeEnum::Compound {
                    Builder.add(&manifold, &sub)?;
                } else if is_manifold_shape(&sub)? {
                    compounds.push(sub);
                } else {
                    non_manifold = sub;
                }
            }
        }
    }
    let (mut items, mut group) = (Vec::new(), Vec::new());
    for sub in Iterator::of(&non_manifold) {
        match sub.shape_type() {
            ShapeEnum::Solid => push_shells(&sub, &mut items, &mut group),
            kind => {
                if !is_manifold && kind == ShapeEnum::Shell {
                    group.push(sub.clone());
                }
                items.push(sub);
            }
        }
    }
    Ok(Parts { manifold: manifold.into(), items, group, is_only_non_manifold })
}

/// The shells of a solid that is not manifold, and the edges and vertices inside of it. They are marked as closed, in the
/// shape itself, as in OCCT.
fn push_shells(solid: &Shape, items: &mut Vec<Shape>, group: &mut Vec<Shape>) {
    for shell in Iterator::of(solid) {
        shell.set_closed(true);
        items.push(shell.clone());
        group.push(shell);
    }
}

/// `STEPControl_ActorWrite::getNMSSRForGroup`: the representation of a group, and whether it was made just now.
fn nmssr_for_group(
    model: &mut StepModel,
    shape_group: Option<&[Shape]>,
    fp: &FinderProcess,
) -> (Ref<NonManifoldSurfaceShapeRepresentation>, bool) {
    let there = shape_group.unwrap_or_default().iter().find_map(|s| fp.find_typed(model, s));
    match there {
        Some(there) => (there, false),
        None => (model.make(NonManifoldSurfaceShapeRepresentation::default()), true),
    }
}

/// `STEPControl_ActorWrite::mergeInfoForNM`: a face that was written for one solid is found for the next one, too, although
/// the healing gave that one a new face.
fn merge_info_for_nm(fp: &mut FinderProcess, healing: &ShapeProcessor) -> Result<()> {
    for (original, result) in healing.modified().iter() {
        if original.shape_type() != ShapeEnum::Face || original.is_same(result) {
            continue;
        }
        if let Some(binder) = fp.find(original).cloned() {
            fp.process.bind(result, binder)?;
        }
    }
    Ok(())
}

/// `STEPControl_ActorWrite::separateShapeToSoloVertex`: the vertices of nested compounds. False, and none of them: there is
/// something else, too.
fn separate_shape_to_solo_vertex(shape: &Shape, vertices: &mut Vec<Shape>) -> bool {
    match shape.shape_type() {
        ShapeEnum::Compound => Iterator::of(shape).all(|s| separate_shape_to_solo_vertex(&s, vertices)),
        ShapeEnum::Vertex => {
            vertices.push(shape.clone());
            true
        }
        _ => {
            vertices.clear();
            false
        }
    }
}

/// `hasGeometry`: whether all faces, or edges without a face, have a surface or a curve.
fn has_geometry(shape: &Shape) -> bool {
    match shape.shape_type() {
        ShapeEnum::Vertex => true,
        ShapeEnum::Edge => {
            let Some(edge) = shape.tshape().and_then(|t| t.edge_data()) else { return false };
            edge.curves.iter().all(|c| !c.is_curve3d() || c.curve3d().is_some())
        }
        ShapeEnum::Face => shape.tshape().and_then(|t| t.face_data()).is_some_and(|f| f.surface.is_some()),
        _ => Iterator::new(shape, false, false).all(|s| has_geometry(&s)),
    }
}

/// `IsManifoldShape`: whether no edge has more than two faces. Compounds inside are not looked at.
fn is_manifold_shape(shape: &Shape) -> Result<bool> {
    let direct = Builder.make_compound();
    for sub in Iterator::of(shape).filter(|s| s.shape_type() != ShapeEnum::Compound) {
        Builder.add(&direct, &sub)?;
    }
    let mut faces = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(&direct, ShapeEnum::Edge, ShapeEnum::Face, &mut faces);
    for (edge, of_edge) in faces.iter() {
        if of_edge.len() > 2 && !bt::degenerated(&topods::edge(edge)?) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `UsedTolerance`: the tolerance that stands in the file.
fn used_tolerance(model: &StepModel, tolerance: Option<f64>, shape: &Shape) -> Result<f64> {
    let parameters = &model.parameters;
    let mut tol = tolerance.unwrap_or(-1.);
    let mode = match parameters.write_precision_mode {
        WritePrecision::Least => -1,
        WritePrecision::Average => 0,
        WritePrecision::Greatest => 1,
        WritePrecision::Session => 2,
    };
    if tol <= 0. && parameters.write_precision_mode == WritePrecision::Session {
        tol = parameters.write_precision_val;
    }
    if tol <= 0. {
        tol = intervalled(ShapeTolerance::new().tolerance(shape, mode, ShapeEnum::Shape)? * 1.5);
    }
    Ok(if tol == 0. { 1e-7 } else { tol })
}

/// `Interface_MSG::Intervalled(value, 3, false)`: the next number below that is 1, 2 or 5 times a power of ten.
fn intervalled(value: f64) -> f64 {
    const MOST: usize = 200;
    let v = if value > 0. { value } else { -value };
    let mut low = 1.;
    if v >= 1. {
        let mut high = 10.;
        for _ in 0..MOST {
            if v < high {
                break;
            }
            low = high;
            high *= 10.;
        }
    } else {
        low = 0.1;
        for _ in 0..MOST {
            if v >= low {
                break;
            }
            low /= 10.;
        }
        if v == 0. {
            return 0.;
        }
    }
    let ratio = v / low;
    let step = if ratio <= 2. {
        1.
    } else if ratio <= 5. {
        2.
    } else {
        5.
    };
    let result = low * step;
    if value < 0. {
        -result
    } else {
        result
    }
}

/// `transferVertex`: the point of a vertex as an element of a set, or an empty one.
fn transfer_vertex(model: &mut StepModel, fp: &mut FinderProcess, vertex: &Shape, factors: &StepFactors) -> Result<GeometricSetSelect> {
    let mut tool = Tool::new(true, model.parameters.write_surface_curve_mode);
    let made = make_step_vertex(model, &topods::vertex(vertex)?, &mut tool, fp, factors)?;
    let point = model.get::<VertexPoint>(made).and_then(|v| v.vertex_geometry);
    Ok(GeometricSetSelect(point.to_any()))
}
