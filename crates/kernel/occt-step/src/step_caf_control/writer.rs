// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl_Writer`: writes a [`Document`] into a file.

use std::collections::{BTreeMap, BTreeSet};

use super::document::bind;
use super::{Color, ColorRgba, Document, ExternFile, Label, Style, Styled};
use crate::destep::{Parameters, StepModelType, StepSchema, WriteAssembly};
use crate::entities::step_basic::{ProductDefinition, ProductDefinitionOrReference, ProductDefinitionRelationship};
use crate::entities::step_repr::{
    AssemblyComponentUsage, CharacterizedDefinition, NextAssemblyUsageOccurrence, ProductDefinitionShape, ProductDefinitionUsage,
    PropertyDefinition, Representation, RepresentationItem, SpecifiedHigherUsageOccurrence,
};
use crate::entities::step_shape::{ContextDependentShapeRepresentation, ShapeDefinitionRepresentation};
use crate::entities::step_visual::{
    CurveStyle, Invisibility, InvisibleItem, LayeredItem, MechanicalDesignGeometricPresentationRepresentation, PointStyle,
    PresentationLayerAssignment, PresentationRepresentation, PresentationStyleAssignment, PresentationStyleByContext, StyledItem,
    SurfaceStyleUsage,
};
use crate::entities::{text, EntityClass, Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::step_construct::{find_entity_at, product_definition, ColorMap, ExternRefs, Part, RenderingProperties, Styles};
use crate::step_control::{self, ReturnStatus, WorkSession};
use crate::step_data::StepModel;
use crate::transfer::{BinderResult, FinderProcess};
use occt_topo::topods::Iterator as Children;
use occt_topo::{Builder, IndexedDataMapOfShape, MapOfShape, Shape, ShapeEnum};

/// `myMapCompMDGPR`: the representation of the styles of each product.
type StyleMap = IndexedDataMapOfShape<Ref<MechanicalDesignGeometricPresentationRepresentation>>;

/// `XCAFPrs_Style`: the colours of a shape as they are written.
#[derive(Clone, Copy, Debug)]
struct PrsStyle {
    surface: Option<ColorRgba>,
    curve: Option<Color>,
    visible: bool,
}

impl PrsStyle {
    const NONE: Self = Self { surface: None, curve: None, visible: true };

    /// The colours of a label: that of the surface and of the curves, for which the generic one stands in.
    fn of(style: &Style) -> Self {
        Self {
            surface: style.surface.or(style.generic),
            curve: style.curve.or(style.generic).map(|c| c.rgb),
            visible: style.visible,
        }
    }

    fn is_colored(&self) -> bool {
        self.surface.is_some() || self.curve.is_some()
    }

    /// `aRenderProps`: only where the surface is transparent.
    fn rendering(&self) -> RenderingProperties {
        match self.surface.map(|c| (c.rgb, 1. - f64::from(c.alpha))) {
            Some((color, transparency)) if transparency > 0. => RenderingProperties::from_color(color, transparency),
            _ => RenderingProperties::default(),
        }
    }
}

pub struct Writer {
    /// `ChangeWriter`.
    pub writer: step_control::Writer,
    /// `ExternFiles`, by name. They are not written by [`Writer::write`]: the caller does that, one after the other.
    pub files: BTreeMap<String, ExternFile>,
    /// `myLabels`: the shape that was written for each label.
    labels: BTreeMap<Label, Shape>,
    /// `myLabEF`: the file of each product that is written into one of its own.
    label_files: BTreeMap<Label, String>,
    /// `myPureRefLabels`: a product or component that is written by itself, in an assembly made for it.
    pure_ref_labels: BTreeMap<Label, Shape>,
    comp_mdgpr: StyleMap,
    /// `SetColorMode`.
    pub color_mode: bool,
    /// `SetNameMode`.
    pub name_mode: bool,
    /// `SetLayerMode`.
    pub layer_mode: bool,
    /// `SetSHUOMode`.
    pub shuo_mode: bool,
    /// `SetCleanDuplicates`.
    pub clean_duplicates: bool,
}

impl Default for Writer {
    fn default() -> Self {
        Self {
            writer: step_control::Writer::default(),
            files: BTreeMap::new(),
            labels: BTreeMap::new(),
            label_files: BTreeMap::new(),
            pure_ref_labels: BTreeMap::new(),
            comp_mdgpr: StyleMap::new(),
            color_mode: true,
            name_mode: true,
            layer_mode: true,
            shuo_mode: true,
            clean_duplicates: false,
        }
    }
}

impl Writer {
    /// `WriteStream`: the text of the main file.
    pub fn write_text(&mut self) -> Result<(Vec<u8>, ReturnStatus)> {
        if self.clean_duplicates {
            self.writer.clean_duplicate_entities();
        }
        self.writer.write_text()
    }

    /// `Write`, but for the other files.
    pub fn write(&mut self, path: &str) -> Result<ReturnStatus> {
        if self.clean_duplicates {
            self.writer.clean_duplicate_entities();
        }
        self.writer.write(path)
    }

    /// `Transfer(doc)`: translates all roots. `multi`: each product into a file of its own, whose name begins with this.
    pub fn transfer(
        &mut self,
        doc: &Document,
        parameters: &Parameters,
        mode: StepModelType,
        multi: Option<&str>,
    ) -> Result<bool> {
        self.transfer_labels(doc, &doc.free_shapes(), parameters, mode, multi)
    }

    /// `Transfer(labels)`.
    pub fn transfer_labels(
        &mut self,
        doc: &Document,
        labels: &[Label],
        parameters: &Parameters,
        mode: StepModelType,
        multi: Option<&str>,
    ) -> Result<bool> {
        self.writer.ws.model.parameters = parameters.clone();
        self.transfer_into(doc, labels, mode, multi, false)
    }

    /// The protected `transfer`. `is_extern_file`: into a file for one product, not the main one.
    fn transfer_into(
        &mut self,
        doc: &Document,
        labels: &[Label],
        mode: StepModelType,
        multi: Option<&str>,
        is_extern_file: bool,
    ) -> Result<bool> {
        if labels.is_empty() {
            return Ok(false);
        }
        self.prepare_unit(doc);
        let mut sub_labels = Vec::new();
        for &label in labels {
            if self.labels.contains_key(&label) {
                continue;
            }
            let Some(shape) = doc.shape_of(label) else { continue };
            let mut parameters = self.writer.ws.model.parameters.clone();
            if let Some(prefix) = multi {
                let assembly = self.transfer_extern_files(doc, label, mode, &mut sub_labels, prefix)?;
                let write_assembly = std::mem::replace(&mut parameters.write_assembly, WriteAssembly::On);
                self.writer.transfer(&assembly, StepModelType::AsIs, &parameters)?;
                self.writer.ws.model.parameters.write_assembly = write_assembly;
                continue;
            }

            let mut assemblies = MapOfShape::new();
            let mut components = Vec::new();
            let mut whole = shape.clone();
            if Document::is_reference(label) {
                // An assembly around it keeps its place.
                whole = Builder.make_compound().into();
                Builder.add(&whole, &shape)?;
                self.pure_ref_labels.insert(label, whole.clone());
                components.push(label);
            }
            if let Some(product) = doc.product_of(label).filter(|&p| doc.products[p].is_assembly()) {
                components.extend(doc.all_components(product));
            }
            for component in components {
                if self.labels.contains_key(&component) {
                    continue;
                }
                let Some(placed) = doc.shape_of(component) else { continue };
                self.labels.insert(component, placed);
                sub_labels.push(component);
                let Some(product) = doc.product_of(component).map(Label::Product) else { continue };
                if self.labels.contains_key(&product) {
                    continue;
                }
                let of_product = doc.shape_of(product).unwrap_or_default();
                if doc.is_assembly(product) {
                    register_assembly(&mut assemblies, &of_product);
                }
                self.labels.insert(product, of_product);
                sub_labels.push(product);
            }
            self.labels.insert(label, shape);
            sub_labels.push(label);
            if doc.is_assembly(label) || Document::is_reference(label) {
                register_assembly(&mut assemblies, &whole);
            }

            self.writer.actor.assemblies = Some(assemblies);
            let done = self.writer.transfer(&whole, mode, &parameters);
            self.writer.actor.assemblies = None;
            done?;
        }

        self.writer.ws.compute_graph();
        if self.name_mode {
            self.write_names(doc, &sub_labels)?;
        }
        if multi.is_some() {
            self.write_extern_refs(doc, &sub_labels);
        } else {
            if self.color_mode {
                self.write_colors(doc, &sub_labels);
            }
            if self.layer_mode {
                self.write_layers(doc, &sub_labels);
            }
            if self.shuo_mode && !is_extern_file {
                self.write_shuos(doc, &sub_labels);
            }
            for &mdgpr in self.comp_mdgpr.values() {
                self.writer.ws.model.add_with_refs(mdgpr);
            }
        }
        self.writer.ws.compute_graph();

        // In a file for one product OCCT looks for the parts in the main file, where they are not.
        if self.writer.ws.model.parameters.write_subshape_names && !is_extern_file {
            for &label in &sub_labels {
                let below: Vec<Label> = match label {
                    Label::Product(p) => {
                        let parts = (0..doc.products[p].sub_shapes.len()).map(|i| Label::SubShape(p, i));
                        doc.components(p).chain(parts).collect()
                    }
                    _ => Vec::new(),
                };
                for sub in below {
                    let (Some(name), Some(shape)) = (label_name(doc, sub), doc.shape_of(sub)) else { continue };
                    let ws = &mut self.writer.ws;
                    if let Some(item) = ws.fp.find_typed::<RepresentationItem>(&ws.model, &shape) {
                        ws.model[item].name = text(name);
                    }
                }
            }
        }
        Ok(true)
    }

    /// `transferExternFiles`: writes each product into a file of its own. What comes back stands for it in the main file.
    fn transfer_extern_files(
        &mut self,
        doc: &Document,
        label: Label,
        mode: StepModelType,
        labels: &mut Vec<Label>,
        prefix: &str,
    ) -> Result<Shape> {
        if let Some(there) = self.labels.get(&label) {
            return Ok(there.clone());
        }
        let compound: Shape = Builder.make_compound().into();
        let (assembly, components) = match label {
            Label::Component(p, _) => (Label::Product(p), vec![label]),
            Label::Product(p) if doc.is_assembly(label) => (label, doc.components(p).collect()),
            _ => {
                labels.push(label);
                self.transfer_extern_file(doc, label, mode, prefix)?;
                self.labels.insert(label, compound.clone());
                return Ok(compound);
            }
        };
        labels.push(assembly);
        for component in components {
            let Some(product) = doc.product_of(component) else { continue };
            let shape = self.transfer_extern_files(doc, Label::Product(product), mode, labels, prefix)?;
            Builder.add(&compound, &shape.located(doc.location(component)))?;
        }
        self.labels.insert(assembly, compound.clone());
        Ok(compound)
    }

    fn transfer_extern_file(&mut self, doc: &Document, label: Label, mode: StepModelType, prefix: &str) -> Result<()> {
        let base = format!("{prefix}{}", label_name(doc, label).unwrap_or_default());
        let names = std::iter::once(format!("{base}.stp")).chain((1..32000).map(|k| format!("{base}_{k}.stp")));
        let mut last = String::new();
        for name in names {
            last = name;
            if !self.files.contains_key(&last) {
                break;
            }
        }

        // OCCT keeps the styles of the products before this one, and so writes these into its file, too.
        let mut writer = step_control::Writer { time_stamp: self.writer.time_stamp.clone(), ..Default::default() };
        writer.new_model(Parameters { write_assembly: WriteAssembly::Off, ..Parameters::default() });
        std::mem::swap(&mut writer, &mut self.writer);
        let styles = std::mem::take(&mut self.comp_mdgpr);
        let done = self.transfer_into(doc, &[label], mode, None, true);
        self.comp_mdgpr = styles;
        std::mem::swap(&mut writer, &mut self.writer);

        let mut file = ExternFile { name: last.clone(), transfer_status: done?, ..ExternFile::default() };
        file.product = doc.product_of(label);
        writer.ws.model.parameters.write_assembly = WriteAssembly::Auto;
        file.ws = writer.ws;
        self.label_files.insert(label, last.clone());
        self.files.insert(last, file);
        Ok(())
    }

    /// `writeExternRefs`.
    fn write_extern_refs(&mut self, doc: &Document, labels: &[Label]) {
        let ws = &mut self.writer.ws;
        let ap203 = ws.model.parameters.write_schema == StepSchema::Ap203;
        let mut refs = ExternRefs::default();
        for &label in labels {
            if doc.is_assembly(label) {
                continue;
            }
            let (Some(file), Some(shape)) = (self.label_files.get(&label), self.labels.get(&label)) else { continue };
            let Some(sdr) = ws.fp.find_typed::<ShapeDefinitionRepresentation>(&ws.model, shape) else { continue };
            let Some(pd) = product_definition(&ws.model, sdr) else { continue };
            refs.add(ws, file, pd, if ap203 { "STEP AP203" } else { "STEP AP214" });
        }
        refs.write(&mut ws.model, ap203);
    }

    /// `writeColors`.
    fn write_colors(&mut self, doc: &Document, labels: &[Label]) {
        let mut styles = Styles::default();
        let mut colors = ColorMap::default();
        for &label in labels {
            // An assembly has no style of its own in a file, but its components have.
            if let Label::Product(p) = label {
                if doc.is_assembly(label) {
                    self.write_colors(doc, &doc.components(p).collect::<Vec<_>>());
                    continue;
                }
            }
            styles.clear();
            let Some(shape) = doc.shape_of(label) else { continue };
            let is_component = matches!(label, Label::Component(..)) || self.pure_ref_labels.contains_key(&label);
            let ws = &mut self.writer.ws;
            let mut top = shape.clone();
            if is_component {
                let Some(there) = doc.find_shape(&shape) else { continue };
                top = doc.products[there].shape.clone();
            }
            let context = Styles::find_context(ws, &top);
            if context.is_none() {
                continue;
            }

            let mut settings: IndexedDataMapOfShape<PrsStyle> = IndexedDataMapOfShape::new();
            let visible = doc.style(label).map_or(true, |s| s.visible);
            let nb_parts = match label {
                Label::Product(p) => doc.products[p].sub_shapes.len(),
                _ => 0,
            };
            let parts = (0..nb_parts).filter_map(|i| Some(Label::SubShape(doc.product_of(label)?, i)));
            for part in std::iter::once(label).chain(parts) {
                let mut style = doc.style(part).map_or(PrsStyle::NONE, PrsStyle::of);
                style.visible |= part != label;
                if style.is_colored() || !visible {
                    if let Some(shape) = doc.shape_of(part) {
                        bind(&mut settings, &shape, style);
                    }
                }
            }
            if settings.is_empty() {
                continue;
            }

            let mut maker = StepStyles {
                doc,
                ws: &mut *ws,
                styles: &mut styles,
                colors: &mut colors,
                settings: &settings,
                comp_mdgpr: &self.comp_mdgpr,
                done: MapOfShape::new(),
            };
            maker.make(&shape, None, None, is_component);

            let model = &mut ws.model;
            if !is_component {
                if let Some(mdgpr) = styles.create_mdgpr(model, context) {
                    bind(&mut self.comp_mdgpr, &top, mdgpr);
                }
            } else if let Some(cdsr) = ws.fp.find_typed::<ContextDependentShapeRepresentation>(model, &shape) {
                styles.create_nauo_srd(model, context, cdsr, None);
                let mdgpr = match self.comp_mdgpr.seek(&top) {
                    Some(&there) => there,
                    None => {
                        let base = Representation { name: text(""), items: Vec::new(), context_of_items: context };
                        let base = PresentationRepresentation { base };
                        let new = model.make(MechanicalDesignGeometricPresentationRepresentation { base });
                        self.comp_mdgpr.add(&top, new);
                        new
                    }
                };
                if model[mdgpr].items.is_empty() && styles.styles().is_empty() {
                    continue;
                }
                model[mdgpr].items.extend(styles.styles().iter().map(|&s| Some(s.into())));
            }
            if !visible {
                write_invisibility(model, styles.styles().iter().map(|s| InvisibleItem(s.to_any())).collect());
            }
        }
    }

    /// `writeNames`.
    fn write_names(&mut self, doc: &Document, labels: &[Label]) -> Result<()> {
        let WorkSession { model, fp, .. } = &mut self.writer.ws;
        for &label in labels {
            let (Some(shape), Some(name)) = (self.labels.get(&label), label_name(doc, label)) else { continue };
            let is_component = matches!(label, Label::Component(..)) || self.pure_ref_labels.contains_key(&label);
            let cdsr = fp.find_typed::<ContextDependentShapeRepresentation>(model, shape).filter(|_| is_component);
            let sdr = if let Some(cdsr) = cdsr {
                let pds = model[cdsr].represented_product_relation.or_null("the product of a component")?;
                if let Some(link) = model.cast::<ProductDefinitionRelationship>(model[pds].definition) {
                    model[link].name = text(&*name);
                }
                self.pure_ref_labels.get(&label).and_then(|s| fp.find_typed(model, s))
            } else {
                fp.find_typed(model, shape)
            };
            if let Some(product) = Part::read_sdr(sdr).product(model) {
                model[product].id = text(&*name);
                model[product].name = text(name);
            }
        }
        Ok(())
    }

    /// `writeLayers`.
    fn write_layers(&mut self, doc: &Document, labels: &[Label]) {
        let written: BTreeSet<Label> = labels.iter().copied().collect();
        let WorkSession { model, fp, .. } = &mut self.writer.ws;
        for layer in &doc.layers {
            let mut items = Vec::new();
            for &label in &layer.members {
                // STEP has no layer for a component or an assembly.
                let is_written = match label {
                    Label::Product(_) => written.contains(&label) && !doc.is_assembly(label),
                    Label::SubShape(p, _) => written.contains(&label) || written.contains(&Label::Product(p)),
                    Label::Instance(_) | Label::Component(..) => false,
                };
                if let Some(shape) = doc.shape_of(label).filter(|_| is_written) {
                    items.extend(find_entities(model, fp, &shape).into_iter().map(|i| LayeredItem(i.to_any())));
                }
            }
            if items.is_empty() {
                continue;
            }
            let assignment = model.make(PresentationLayerAssignment {
                name: text(trim(&layer.name)),
                description: text(if layer.visible { "visible" } else { "invisible" }),
                assigned_items: items,
            });
            model.add_with_refs(assignment);
            if !layer.visible {
                write_invisibility(model, vec![InvisibleItem(assignment.to_any())]);
            }
        }
    }

    /// `writeSHUOs`: the styles of components for one place in the tree only.
    fn write_shuos(&mut self, doc: &Document, labels: &[Label]) {
        let mut done = BTreeSet::new();
        for &label in labels {
            let Label::Product(p) = label else { continue };
            if !self.labels.contains_key(&label) || !doc.is_assembly(label) {
                continue;
            }
            for component in doc.components(p) {
                for (i, instance) in doc.instance_styles.iter().enumerate() {
                    if instance.path.first() != Some(&component) || !done.insert(i) {
                        continue;
                    }
                    let Some(style) = shuo_style(doc, i) else { continue };
                    let ws = &mut self.writer.ws;
                    let shapes: Option<Vec<Shape>> = instance.path.iter().map(|&l| doc.shape_of(l)).collect();
                    let Some(shapes) = shapes else { continue };
                    let (Some(shuo), Some(shape)) = (write_shuo(ws, &shapes), shapes.last()) else { continue };
                    let pds = ws.model.make(ProductDefinitionShape {
                        base: PropertyDefinition {
                            name: text("SHUO"),
                            description: None,
                            definition: CharacterizedDefinition(shuo.to_any()),
                        },
                    });
                    create_shuo_styled_item(ws, style, pds, shape, doc, &mut self.comp_mdgpr);
                }
            }
        }
    }

    /// `prepareUnit`.
    fn prepare_unit(&mut self, doc: &Document) {
        self.writer.ws.model.set_local_length_unit(doc.length_unit.unwrap_or(1.));
    }
}

/// `STEPCAFControl_ActorWrite::RegisterAssembly`.
fn register_assembly(assemblies: &mut MapOfShape, shape: &Shape) {
    if !shape.is_null() && shape.shape_type() == ShapeEnum::Compound {
        assemblies.add(shape);
    }
}

fn trim(name: &str) -> &str {
    name.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\u{b}')
}

/// `GetLabelName`: the name of a label without the blanks around it. `None`: it has none.
fn label_name(doc: &Document, label: Label) -> Option<&str> {
    doc.name(label).filter(|n| !n.is_empty()).map(trim)
}

fn write_invisibility(model: &mut StepModel, invisible_items: Vec<InvisibleItem>) {
    let invisibility = model.make(Invisibility { invisible_items });
    model.add_with_refs(invisibility);
}

/// `FindEntities`: the items that were written for a shape, or for what is in it.
fn find_entities(model: &StepModel, fp: &FinderProcess, shape: &Shape) -> Vec<Ref<RepresentationItem>> {
    if let Some(item) = find_entity_at(model, fp, shape).0 {
        return vec![item];
    }
    let Some(binder) = fp.find(shape) else { return Vec::new() };
    match binder.results.first() {
        Some(BinderResult::TransientList(list)) => list.iter().filter_map(|&r| model.cast(r)).collect(),
        _ => Children::of(shape).filter_map(|s| find_entity_at(model, fp, &s).0).collect(),
    }
}

/// `getStyledItem`: the style of the product of a component, which the one of the component overrides.
fn styled_item(ws: &WorkSession, shape: &Shape, doc: &Document, comp_mdgpr: &StyleMap) -> Handle<StyledItem> {
    let model = &ws.model;
    let top = &doc.products[doc.find_shape(shape)?].shape;
    let mdgpr = *comp_mdgpr.seek(top)?;
    let of_top = find_entities(model, &ws.fp, top);
    let is_it = |&style: &Ref<StyledItem>| {
        let is_of_component = |&s: &Ref<PresentationStyleAssignment>| model.is_kind(s, PresentationStyleByContext::CLASS);
        (of_top.is_empty() || model[style].item.is_some_and(|i| of_top.contains(&i)))
            && model[style].styles.iter().flatten().any(|s| !is_of_component(s))
    };
    model[mdgpr].items.iter().filter_map(|&i| model.cast::<StyledItem>(i)).find(is_it)
}

/// `setDefaultInstanceColor`: gives a component that has only become invisible the style of its product.
fn set_default_instance_color(model: &mut StepModel, style: Handle<StyledItem>, psa: Ref<PresentationStyleAssignment>) {
    let Some(style) = style else { return };
    for above in model[style].styles.clone() {
        let Some(above) = above.filter(|&a| !model.is_kind(a, PresentationStyleByContext::CLASS)) else { return };
        let styles = model[above].styles.clone();
        let known = [PointStyle::CLASS, CurveStyle::CLASS, SurfaceStyleUsage::CLASS];
        if !styles.is_empty() && styles.iter().all(|&s| known.iter().any(|&c| model.is_kind(s, c))) {
            model[psa].styles = styles;
            return;
        }
    }
}

/// What `MakeSTEPStyles` works with.
struct StepStyles<'a> {
    doc: &'a Document,
    ws: &'a mut WorkSession,
    styles: &'a mut Styles,
    colors: &'a mut ColorMap,
    settings: &'a IndexedDataMapOfShape<PrsStyle>,
    comp_mdgpr: &'a StyleMap,
    done: MapOfShape,
}

impl StepStyles<'_> {
    /// `MakeSTEPStyles`: the styles of a shape and of all its parts. `over`: the style that is overridden. `inherit`: the
    /// colours of the shape around it, if no item was found for that.
    fn make(&mut self, shape: &Shape, mut over: Handle<StyledItem>, inherit: Option<PrsStyle>, is_component: bool) {
        if !self.done.add(shape) {
            return;
        }
        let mut style = inherit.unwrap_or(PrsStyle::NONE);
        if let Some(own) = self.settings.seek(shape) {
            style.visible &= own.visible;
            style.curve = own.curve.or(style.curve);
            style.surface = own.surface.or(style.surface);
        }
        let model = &mut self.ws.model;
        let mut surface = style.surface.map(|c| Styles::encode_color_once(model, c.rgb, self.colors));
        let curve = style.curve.map(|c| Styles::encode_color_once(model, c, self.colors));
        let mut has_own = style.is_colored() || !style.visible;
        let mut made = over;
        // The parts of a compound inherit its colours.
        if has_own && (shape.shape_type() != ShapeEnum::Compound || is_component) {
            let items = find_entities(&self.ws.model, &self.ws.fp, shape);
            if is_component && !items.is_empty() {
                over = styled_item(self.ws, shape, self.doc, self.comp_mdgpr).or(over);
            }
            let model = &mut self.ws.model;
            for item in items {
                let is_default = !style.visible && surface.is_none() && curve.is_none();
                let rendering = if is_default { RenderingProperties::default() } else { style.rendering() };
                if is_default {
                    surface = Some(Styles::encode_color_once(model, Color::WHITE, self.colors));
                }
                let Some(psa) = Styles::make_color_psa(model, surface, curve, &rendering, is_component) else { continue };
                if is_default && is_component {
                    set_default_instance_color(model, over, psa);
                }
                made = Some(self.styles.add_for_item(model, item, psa, over));
                has_own = false;
            }
        }
        if shape.shape_type() == ShapeEnum::Edge || is_component {
            return;
        }
        for part in Children::of(shape) {
            self.make(&part, made, has_own.then_some(style), false);
        }
    }
}

/// `getSHUOstyle`: no colour is transparent, and what is invisible has none. `None`: there is nothing to write.
fn shuo_style(doc: &Document, place: usize) -> Option<PrsStyle> {
    let style = doc.style(Styled::InstanceStyle(place))?;
    if !style.visible {
        return Some(PrsStyle { visible: false, ..PrsStyle::NONE });
    }
    let mut style = PrsStyle::of(style);
    style.surface = style.surface.map(|c| c.rgb.into());
    style.is_colored().then_some(style)
}

/// `getProDefinitionOfNAUO`: the product definition and the link of a component. `is_relating`: the definition of the
/// assembly, not of the component.
fn pro_definition_of_nauo(
    ws: &WorkSession,
    shape: &Shape,
    is_relating: bool,
) -> Option<(Ref<ProductDefinition>, Ref<NextAssemblyUsageOccurrence>)> {
    let model = &ws.model;
    let cdsr = ws.fp.find_typed::<ContextDependentShapeRepresentation>(model, shape)?;
    let pds = model[cdsr].represented_product_relation?;
    let shareds = ws.tp.graph.shareds(model, pds);
    let nauo = shareds.into_iter().find_map(|r| model.cast::<NextAssemblyUsageOccurrence>(r))?;
    let link = &model[nauo];
    let pd = if is_relating { link.relating_product_definition } else { link.related_product_definition };
    Some((model.cast(pd)?, nauo))
}

/// `writeSHUO`: writes the way down to one place in the tree, given by the shapes of the components on it. The usage at the
/// top of it is not put into the model.
fn write_shuo(ws: &mut WorkSession, shapes: &[Shape]) -> Handle<SpecifiedHigherUsageOccurrence> {
    let usage = |relating: Ref<ProductDefinition>, related: Ref<ProductDefinition>| AssemblyComponentUsage {
        base: ProductDefinitionUsage {
            base: ProductDefinitionRelationship {
                id: text(""),
                name: text(""),
                description: None,
                relating_product_definition: ProductDefinitionOrReference(relating.to_any()),
                related_product_definition: ProductDefinitionOrReference(related.to_any()),
            },
        },
        reference_designator: None,
    };
    let [first, second, ..] = shapes else { return None };
    let (relating, upper) = pro_definition_of_nauo(ws, first, true)?;
    let (related, next) = pro_definition_of_nauo(ws, second, false)?;
    let top = ws.model.make(SpecifiedHigherUsageOccurrence {
        base: usage(relating, related),
        upper_usage: Some(upper.into()),
        next_usage: Some(next),
    });
    // Each usage refers to the one above it. They are filled and put into the model from the bottom up.
    let mut usages = vec![top];
    usages.extend((2..shapes.len()).map(|_| ws.model.make(SpecifiedHigherUsageOccurrence::default())));
    for i in (1..usages.len()).rev() {
        pro_definition_of_nauo(ws, &shapes[i], true)?;
        let (related, next) = pro_definition_of_nauo(ws, &shapes[i + 1], false)?;
        ws.model[usages[i]] = SpecifiedHigherUsageOccurrence {
            base: usage(relating, related),
            upper_usage: Some(usages[i - 1].into()),
            next_usage: Some(next),
        };
        ws.model.add_with_refs(usages[i]);
    }
    Some(top)
}

/// `createSHUOStyledItem`. `false`: nothing was written for the shape.
fn create_shuo_styled_item(
    ws: &mut WorkSession,
    style: PrsStyle,
    pds: Ref<ProductDefinitionShape>,
    shape: &Shape,
    doc: &Document,
    comp_mdgpr: &mut StyleMap,
) -> bool {
    let mut styles = Styles::default();
    let model = &mut ws.model;
    let mut surface = style.surface.map(|c| Styles::encode_color(model, c.rgb));
    let curve = style.curve.map(|c| Styles::encode_color(model, c));
    let is_default = surface.is_none() && curve.is_none() && !style.visible;
    if is_default {
        surface = Some(Styles::encode_color(model, Color::WHITE));
    }
    let Some(psa) = Styles::make_color_psa(model, surface, curve, &style.rendering(), true) else { return false };
    let Some(cdsr) = ws.fp.find_typed::<ContextDependentShapeRepresentation>(model, shape) else { return false };
    let mut top = shape.clone();
    let mut context = Styles::find_context(ws, shape);
    if context.is_none() {
        let Some(product) = doc.find_shape(shape) else { return false };
        top = doc.products[product].shape.clone();
        context = Styles::find_context(ws, &top);
    }
    if context.is_none() {
        return false;
    }
    let Some(&item) = find_entities(&ws.model, &ws.fp, shape).first() else { return false };
    let over = styled_item(ws, shape, doc, comp_mdgpr);

    let model = &mut ws.model;
    let made = styles.add_for_item(model, item, psa, over);
    styles.create_nauo_srd(model, context, cdsr, Some(pds));
    match comp_mdgpr.seek(&top) {
        Some(&mdgpr) => model[mdgpr].items.push(Some(made.into())),
        None => {
            if let Some(mdgpr) = styles.create_mdgpr(model, context) {
                comp_mdgpr.add(&top, mdgpr);
            }
        }
    }
    if !style.visible {
        if is_default {
            set_default_instance_color(model, over, psa);
        }
        write_invisibility(model, vec![InvisibleItem(made.to_any())]);
    }
    true
}
