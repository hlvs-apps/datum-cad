// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl_Reader`: reads a file into a [`Document`].

use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use super::document::{bind, Styled};
use super::{path_beside, Color, ColorRgba, ColorType, Document, ExternFile, Files, Label, Style};
use crate::destep::Parameters;
use crate::entities::step_basic::{Product, ProductDefinition, ProductDefinitionRelationship, ProductDefinitionWithAssociatedDocuments};
use crate::entities::step_geom::Axis2Placement3d;
use crate::entities::step_repr::{
    AssemblyComponentUsage, ItemDefinedTransformation, NextAssemblyUsageOccurrence, ProductDefinitionShape, RepresentationItem,
    RepresentationRelationship, ShapeRepresentationRelationship, ShapeRepresentationRelationshipWithTransformation,
    SpecifiedHigherUsageOccurrence,
};
use crate::entities::step_shape::{
    ClosedShell, ConnectedFaceSet, EdgeLoop, ManifoldSolidBrep, OpenShell, ShapeDefinitionRepresentation, ShapeRepresentation,
    ShellBasedSurfaceModel,
};
use crate::entities::step_visual::{
    ContextDependentOverRidingStyledItem, Invisibility, OverRidingStyledItem, PresentationLayerAssignment,
    PresentationStyleByContext, StyledItem, StyledItemTarget,
};
use crate::entities::{EntityClass, Handle, Ref, SelectType, Text, ToAny};
use crate::error::{Result, StepError};
use crate::interface::Graph;
use crate::step_construct::{names_step, ExternRefs, StyleColours, Styles};
use crate::step_control::{self, ReturnStatus, WorkSession};
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::make_axis2_placement;
use crate::transfer::TransientProcess;
use occt_gp::{Ax3, Trsf};
use occt_topo::topods::Iterator as Children;
use occt_topo::{IndexedDataMapOfShape, Location, MapOfShape, Shape, ShapeEnum};

/// `ShapeLabelMap`.
type ShapeLabels = IndexedDataMapOfShape<Label>;
/// `ShapePDMap`: the product of each shape of the file.
type ShapeProducts = IndexedDataMapOfShape<Ref<ProductDefinition>>;
/// `PDFileMap`: the products of the file, each with the path of its file in [`Reader::files`] if its shape is not in this one.
type PdFiles = BTreeMap<Ref<ProductDefinition>, Option<String>>;

/// `SetColorMode` and the like are in the parameters that [`Reader::read`] gets: `read_color`, `read_name`, `read_layer`,
/// `read_subshape_names`.
#[derive(Default)]
pub struct Reader {
    /// `ChangeReader`.
    pub reader: step_control::Reader,
    /// `ExternFiles`, by their paths.
    pub files: BTreeMap<String, ExternFile>,
    /// Where the files are read from that the file names.
    pub others: Option<Rc<dyn Files>>,
    /// `GetShapeLabelMap`.
    pub shape_labels: ShapeLabels,
    /// `SetSHUOMode`.
    pub shuo_mode: bool,
    /// The paths of the files that are being read, each one named by the one before.
    reading: Vec<String>,
}

/// So many files may name each other in turn.
const MAX_FILES_DEEP: usize = 32;

impl Reader {
    /// `ReadFile`.
    pub fn read_file(&mut self, path: &str, parameters: Parameters) -> Result<()> {
        self.reader.read_file(path, parameters)
    }

    /// `ReadStream`.
    pub fn read(&mut self, name: &str, text: Vec<u8>, parameters: Parameters) -> Result<()> {
        self.reader.read(name, text, parameters)
    }

    /// `Transfer(doc)`: translates all roots of the file. `false`: there was nothing.
    pub fn transfer(&mut self, doc: &mut Document) -> Result<bool> {
        Ok(self.transfer_root(None, doc)?.is_some())
    }

    /// `TransferOneRoot`: `num` from 1 on.
    pub fn transfer_one_root(&mut self, num: usize, doc: &mut Document) -> Result<bool> {
        Ok(self.transfer_root(Some(num), doc)?.is_some())
    }

    /// The protected `Transfer`: one root or all. The labels of what was added. OCCT takes the shapes of another file that this
    /// one names as one; here each stays a shape of its own.
    fn transfer_root(&mut self, num: Option<usize>, doc: &mut Document) -> Result<Option<Vec<Label>>> {
        self.reader.clear_shapes();
        let mut factors = StepFactors::default();
        self.prepare_units(doc, &mut factors);

        let nb = self.reader.roots_for_transfer()?.len();
        let roots = match num {
            None => 1..=nb,
            Some(n) => n..=n,
        };
        if roots.is_empty() || *roots.end() > nb {
            return Ok(None);
        }
        for i in roots {
            self.reader.transfer_one_root(i)?;
        }
        if self.reader.shapes().is_empty() {
            return Ok(None);
        }

        let mut all_shapes = MapOfShape::new();
        for shape in self.reader.shapes() {
            fill_shapes_map(shape, &mut all_shapes);
        }

        // Which of the shapes are those of products and representations: it tells the compounds that are assemblies from those
        // that are only a set of shapes.
        let mut new_shapes = MapOfShape::new();
        let mut products = ShapeProducts::new();
        let mut files = PdFiles::new();
        let ws = &mut self.reader.ws;
        for r in ws.model.entities() {
            let pd = ws.model.cast::<ProductDefinition>(r);
            if pd.is_none() && !ws.model.is_kind(r, ShapeRepresentation::CLASS) {
                continue;
            }
            let Some(shape) = ws.tp.shape_result(r).filter(|s| !s.is_null() && all_shapes.contains(s)) else { continue };
            new_shapes.add(shape);
            if let Some(pd) = pd {
                bind(&mut products, shape, pd);
                files.insert(pd, None);
            }
        }

        let mut refs = ExternRefs::default();
        refs.load(ws);
        for i in 0..refs.refs.len() {
            let Some(says_step) = refs.is_step(&self.reader.ws.model, i) else { continue };
            let (main, others) = (self.reader.ws.loaded_file.clone(), self.others.clone());
            let exists = &mut |name: &str| others.as_ref().is_some_and(|files| files.exists(&path_beside(&main, name)));
            let name = refs.file_name(&mut self.reader.ws, i, exists);
            if name.is_empty() {
                continue;
            }
            // Drawings and lists of parts are documents of a product, too.
            let is_document = !says_step && !names_step(&name) && !exists(&name);
            let path = path_beside(&main, &name);
            let is_main = path.eq_ignore_ascii_case(&main);
            if let Some(file) = refs.doc_file(i).filter(|_| is_main) {
                self.reader.ws.tp.add_warning(file, "External reference file is the same main file");
            }
            let Some(pd) = refs.prod_def(i).filter(|pd| files.contains_key(pd)) else { continue };
            if is_main || is_document {
                let why = Some("that is the file itself".to_string()).filter(|_| is_main);
                let file = ExternFile { name, why, is_document, ..ExternFile::default() };
                self.files.entry(path.clone()).or_insert(file);
            } else {
                self.read_extern_file(&name, &path, doc)?;
            }
            files.insert(pd, Some(path));
        }

        let shapes = self.reader.shapes().to_vec();
        let mut labels = Vec::new();
        for shape in &shapes {
            labels.extend(self.add_shape(shape, doc, &new_shapes, &products, &files)?);
        }

        let parameters = &self.reader.ws.model.parameters;
        let (color, name, layer) = (parameters.read_color, parameters.read_name, parameters.read_layer);
        if color {
            self.read_colors(doc, &factors)?;
        }
        if name {
            self.read_names(doc, &files);
        }
        if layer {
            self.read_layers(doc);
        }
        if self.shuo_mode {
            self.read_shuos(doc)?;
        }
        self.expand_sub_shapes(doc, &products)?;
        doc.update_assemblies()?;
        Ok(Some(labels))
    }

    /// `FindInstance`: the label of a component. `None`: its product was not translated.
    pub fn find_instance(
        nauo: Ref<NextAssemblyUsageOccurrence>,
        doc: &Document,
        ws: &WorkSession,
        labels: &ShapeLabels,
    ) -> Option<Label> {
        let shape = ws.tp.shape_result(nauo)?;
        labels.seek(shape).copied().or_else(|| doc.search(shape, true))
    }

    /// `AddShape`: adds a shape and, if it is an assembly, its components.
    fn add_shape(
        &mut self,
        shape: &Shape,
        doc: &mut Document,
        new_shapes: &MapOfShape,
        products: &ShapeProducts,
        files: &PdFiles,
    ) -> Result<Option<Label>> {
        if shape.is_null() {
            return Ok(None);
        }
        if let Some(&label) = self.shape_labels.seek(shape) {
            return Ok(Some(label));
        }
        if !shape.location().is_identity() {
            self.add_shape(&shape.located(Location::default()), doc, new_shapes, products, files)?;
            let label = doc.add_shape(shape);
            note(&mut self.shape_labels, shape, label);
            return Ok(label);
        }
        if shape.shape_type() != ShapeEnum::Compound {
            let label = doc.add_shape(shape);
            note(&mut self.shape_labels, shape, label);
            return Ok(label);
        }

        let parts: Vec<Shape> = Children::of(shape).collect();
        let is_assembly = parts.iter().any(|p| new_shapes.contains(&p.located(Location::default())));
        let file = products.seek(shape).and_then(|pd| files.get(pd)?.clone());
        // A shape of its own counts for more than one in another file.
        if let Some(product) = file.as_ref().filter(|_| parts.is_empty()).and_then(|path| self.files.get(path)?.product) {
            let label = Some(Label::Product(product));
            doc.products[product].extern_file = file.and_then(|path| Some(self.files.get(&path)?.name.clone()));
            note(&mut self.shape_labels, shape, label);
            return Ok(label);
        }
        let label = if is_assembly {
            let assembly = doc.new_shape();
            for part in &parts {
                let at_origin = part.located(Location::default());
                let below = self.add_shape(&at_origin, doc, new_shapes, products, files)?;
                if let Some(product) = below.and_then(|l| doc.product_of(l)) {
                    let component = doc.add_component(assembly, product, part.location().clone());
                    note(&mut self.shape_labels, part, component);
                }
            }
            Some(Label::Product(assembly))
        } else {
            doc.add_shape(shape)
        };
        if let (Some(Label::Product(p)), Some(file)) = (label, file) {
            doc.products[p].extern_file = self.files.get(&file).map(|f| f.name.clone());
        }
        note(&mut self.shape_labels, shape, label);
        Ok(label)
    }

    /// `ReadExternFile`: reads the file at `path`, once, into the same document. What keeps it from being read is noted
    /// with it, for whoever needs its shape.
    fn read_extern_file(&mut self, name: &str, path: &str, doc: &mut Document) -> Result<()> {
        if let Some(known) = self.files.get(path) {
            // OCCT reads files that name each other for ever.
            if self.reading.iter().any(|open| open == path) {
                return Err(StepError::raised(format!("the file `{}` is a component of itself", known.name)));
            }
            return Ok(());
        }
        self.files.insert(path.into(), ExternFile { name: name.into(), ..ExternFile::default() });
        let Some(others) = self.others.clone() else { return Ok(()) };
        if self.reading.len() >= MAX_FILES_DEEP {
            return Err(StepError::raised(format!("more than {MAX_FILES_DEEP} files are components of each other")));
        }
        let text = match others.read(path) {
            Ok(text) => text,
            Err(e) => {
                self.note_extern_file(path, |file| {
                    file.load_status = ReturnStatus::Error;
                    file.why = Some(e.to_string());
                });
                return Ok(());
            }
        };
        let mut reader = Self { others: Some(others), shuo_mode: self.shuo_mode, ..Self::default() };
        reader.files = std::mem::take(&mut self.files);
        reader.reading = std::mem::take(&mut self.reading);
        reader.reading.push(path.into());
        let parameters = self.reader.ws.model.parameters.clone();
        let read = reader.read(path, text, parameters).and_then(|()| reader.transfer_root(None, doc));
        reader.reading.pop();
        self.files = std::mem::take(&mut reader.files);
        self.reading = std::mem::take(&mut reader.reading);
        self.note_extern_file(path, |file| {
            file.ws = std::mem::take(&mut reader.reader.ws);
        });
        self.note_extern_file(path, |file| match read {
            Ok(labels) => {
                file.load_status = ReturnStatus::Done;
                file.transfer_status = labels.is_some();
                file.product = labels.and_then(|labels| doc.product_of(*labels.first()?));
                file.why = file.product.is_none().then(|| "there is no shape in it".into());
            }
            Err(e) => {
                file.load_status = ReturnStatus::Fail;
                file.why = Some(e.to_string());
            }
        });
        Ok(())
    }

    fn note_extern_file(&mut self, path: &str, note: impl FnOnce(&mut ExternFile)) {
        if let Some(file) = self.files.get_mut(path) {
            note(file);
        }
    }

    /// `ReadColors`. `false`: there are none.
    fn read_colors(&self, doc: &mut Document, factors: &StepFactors) -> Result<bool> {
        let ws = &self.reader.ws;
        let mut styles = Styles::default();
        if !styles.load_styles(&ws.model) {
            return Ok(false);
        }
        let invisible: BTreeSet<_> = Styles::load_invis_styles(&ws.model).into_iter().collect();
        // Those of whole representations first: the others override them.
        for (list, is_root) in [(styles.root_styles(), true), (styles.styles(), false)] {
            for &style in list {
                if !is_overriden(&ws.model, &ws.tp.graph, style, is_root) {
                    set_style(ws, &self.shape_labels, doc, &invisible, style, factors)?;
                }
            }
        }
        propagate_color_to_parts(doc);
        Ok(true)
    }

    /// `ReadNames`.
    fn read_names(&self, doc: &mut Document, files: &PdFiles) {
        let ws = &self.reader.ws;
        let model = &ws.model;
        let filled = |t: &Text| t.as_deref().filter(|t| t.chars().any(|c| c.is_ascii_graphic() || !c.is_ascii())).map(String::from);
        let or_id = |id: &Text| id.as_deref().unwrap_or("").to_string();
        // A component without a `ProductDefinitionShape` gets the name of what came before it.
        let mut name = String::new();
        for r in model.entities() {
            let class = model.class_of(r);
            if class == NextAssemblyUsageOccurrence::CLASS {
                let Some(nauo) = model.cast::<NextAssemblyUsageOccurrence>(r) else { continue };
                for pds in ws.tp.graph.sharings_of::<ProductDefinitionShape>(model, nauo) {
                    let Some(link) = model.get::<ProductDefinitionRelationship>(model[pds].definition) else { continue };
                    name = filled(&link.description).or_else(|| filled(&link.name)).unwrap_or_else(|| or_id(&link.id));
                }
                if let Some(label) = Self::find_instance(nauo, doc, ws, &self.shape_labels) {
                    doc.set_name(label, &*name);
                }
            } else if class == ProductDefinition::CLASS || class == ProductDefinitionWithAssociatedDocuments::CLASS {
                let Some(pd) = model.cast::<ProductDefinition>(r) else { continue };
                name = Self::product_of(model, pd).map_or_else(String::new, |p| {
                    let product = &model[p];
                    filled(&product.name).unwrap_or_else(|| or_id(&product.id))
                });
                // A product in another file has the name that it has here.
                let elsewhere = files.get(&pd).and_then(|path| self.files.get(path.as_ref()?)?.product);
                let label = elsewhere.map(Label::Product);
                if let Some(label) = label.or_else(|| label_from_pd(pd, doc, &ws.tp, &self.shape_labels)) {
                    doc.set_name(label, &*name);
                }
            }
        }
    }

    /// `ReadLayers`.
    fn read_layers(&self, doc: &mut Document) {
        let ws = &self.reader.ws;
        for assignment in ws.model.entities_of::<PresentationLayerAssignment>() {
            let visible = ws.tp.graph.sharings_of::<Invisibility>(&ws.model, assignment).next().is_none();
            let mut layer = None;
            for &item in &ws.model[assignment].assigned_items {
                let Some(shape) = ws.tp.shape_result(item) else { continue };
                let Some(label) = doc.search_part(shape) else { continue };
                let name = ws.model[assignment].name.as_deref().unwrap_or("");
                let layer = *layer.get_or_insert_with(|| doc.add_layer(name, visible));
                doc.layers[layer].members.push(label);
            }
            if let Some(layer) = layer {
                doc.layers[layer].visible = visible;
            }
        }
    }

    /// `ReadSHUOs`: the styles of components for one place in the tree only. `false`: there are no styles.
    fn read_shuos(&self, doc: &mut Document) -> Result<bool> {
        let ws = &self.reader.ws;
        let model = &ws.model;
        let mut styles = Styles::default();
        if !styles.load_styles(model) {
            return Ok(false);
        }
        let invisible: BTreeSet<_> = Styles::load_invis_styles(model).into_iter().collect();
        for &style in styles.styles() {
            let visible = !invisible.contains(&style);
            let colours = Styles::colors(model, style)?;
            if !colours.is_any() && visible || !colours.is_component {
                continue;
            }
            let Some(sr) = find_styled_sr(model, style) else { continue };
            for shuo in usages(model, &ws.tp.graph, sr).filter_map(|u| model.cast::<SpecifiedHigherUsageOccurrence>(u)) {
                let Some(place) = set_shuo_into_doc(ws, shuo, doc, &self.shape_labels) else { continue };
                set_colours(model, doc, Styled::InstanceStyle(place), &colours)?;
                if !visible {
                    doc.set_visibility(Styled::InstanceStyle(place), false);
                }
            }
        }
        Ok(true)
    }

    /// `SettleShapeData`: gives an item's shape a label with the name of the item, if it has one.
    fn settle_shape_data(&self, item: Handle<RepresentationItem>, product: usize, doc: &mut Document) {
        let ws = &self.reader.ws;
        let Some(name) = item.and_then(|i| ws.model[i].name.as_deref()).filter(|n| !n.is_empty()) else { return };
        let Some(shape) = ws.tp.shape_result(item) else { return };
        if let Some(label) = doc.add_sub_shape(product, shape) {
            doc.set_name(label, name);
            doc.set_sub_shape(label, shape);
        }
    }

    /// `ExpandSubShapes`: adds the parts of all shapes that have a name of their own (`read_subshape_names`).
    fn expand_sub_shapes(&self, doc: &mut Document, products: &ShapeProducts) -> Result<()> {
        let (model, graph) = (&self.reader.ws.model, &self.reader.ws.tp.graph);
        if !model.parameters.read_subshape_names {
            return Ok(());
        }
        for (shape, &pd) in products.iter() {
            let Some(&sdr) = graph.typed_sharings::<ShapeDefinitionRepresentation>(model, pd)?.first() else { continue };
            let Some(representation) = model.cast::<ShapeRepresentation>(model[sdr].base.used_representation) else { continue };
            let items = collect_representation_items(model, graph, representation)?;
            let Some(&Label::Product(product)) = self.shape_labels.seek(shape) else { continue };
            // The parts of an assembly belong to its components.
            if doc.is_assembly(Label::Product(product)) {
                continue;
            }
            let solids: Vec<_> = items.iter().filter_map(|&i| model.cast::<ManifoldSolidBrep>(i)).collect();
            for &solid in &solids {
                if solids.len() > 1 {
                    self.settle_shape_data(Some(solid.into()), product, doc);
                }
                self.expand_shell(model[solid].outer, product, doc);
            }
            for surfaces in items.iter().filter_map(|&i| model.get::<ShellBasedSurfaceModel>(i)) {
                for &shell in &surfaces.sbsm_boundary {
                    let open = model.cast::<OpenShell>(shell).map(Into::into);
                    self.expand_shell(open.or(model.cast::<ClosedShell>(shell).map(Into::into)), product, doc);
                }
            }
        }
        Ok(())
    }

    /// `ExpandShell`: the shell, its faces, loops, edges and vertices.
    fn expand_shell(&self, shell: Handle<ConnectedFaceSet>, product: usize, doc: &mut Document) {
        let model = &self.reader.ws.model;
        let Some(shell) = shell else { return };
        self.settle_shape_data(Some(shell.into()), product, doc);
        for &face in model[shell].cfs_faces.iter().flatten() {
            self.settle_shape_data(Some(face.into()), product, doc);
            for bound in model[face].bounds.iter().flatten() {
                let Some(wire) = model[*bound].bound else { continue };
                self.settle_shape_data(Some(wire.into()), product, doc);
                let Some(edges) = model.get::<EdgeLoop>(wire).filter(|_| model.class_of(wire) == EdgeLoop::CLASS) else {
                    continue;
                };
                for edge in edges.edge_list.iter().flatten().filter_map(|&e| model[e].edge_element) {
                    self.settle_shape_data(Some(edge.into()), product, doc);
                    for vertex in [model[edge].edge_start, model[edge].edge_end] {
                        self.settle_shape_data(vertex.map(Into::into), product, doc);
                    }
                }
            }
        }
    }

    /// `prepareUnits`: the unit of the document is that in which the shapes are read.
    fn prepare_units(&mut self, doc: &mut Document, factors: &mut StepFactors) {
        let unit = *doc.length_unit.get_or_insert(1.);
        factors.cascade_unit = unit;
        self.reader.ws.model.set_local_length_unit(unit);
    }

    /// `getProductFromProductDefinition`.
    fn product_of(model: &StepModel, pd: Ref<ProductDefinition>) -> Handle<Product> {
        model[model[pd].formation?].of_product
    }
}

/// `if (!map.IsBound(shape)) map.Bind(shape, label)`.
fn note(labels: &mut ShapeLabels, shape: &Shape, label: Option<Label>) {
    if let Some(label) = label {
        labels.add(shape, label);
    }
}

/// `FillShapesMap`: the shape without its location and, if it is a compound, what is in it.
fn fill_shapes_map(shape: &Shape, map: &mut MapOfShape) {
    let mut todo = vec![shape.located(Location::default())];
    while let Some(shape) = todo.pop() {
        occt_parallel::tick();
        if !shape.is_null() && map.add(&shape) && shape.shape_type() == ShapeEnum::Compound {
            todo.extend(Children::of(&shape).map(|s| s.located(Location::default())));
        }
    }
}

/// `findStyledSR`: the representation of the component that a style is for.
fn find_styled_sr(model: &StepModel, style: Ref<StyledItem>) -> Handle<ShapeRepresentation> {
    let contexts = model[style].styles.iter().filter_map(|&s| model.get::<PresentationStyleByContext>(s));
    contexts.map(|c| c.style_context).find_map(|c| model.cast(c))
}

/// The usages of products that a representation is for.
fn usages<'a>(
    model: &'a StepModel,
    graph: &'a Graph,
    sr: Ref<ShapeRepresentation>,
) -> impl Iterator<Item = Ref<AssemblyComponentUsage>> + 'a {
    graph
        .sharings_of::<ShapeDefinitionRepresentation>(model, sr)
        .filter_map(|sdr| model.get::<ProductDefinitionShape>(model[sdr].base.definition))
        .filter_map(|pds| model.cast(pds.definition))
}

/// `propagateColorToParts`: gives the components of assemblies the colours of these, where they have none.
///
/// The C++ goes down again each time an assembly is used. That changes nothing if its style is what it was the last time.
fn propagate_color_to_parts(doc: &mut Document) {
    let mut last: BTreeMap<usize, Style> = BTreeMap::new();
    for label in doc.free_shapes() {
        let mut way: Vec<(usize, usize)> = doc.product_of(label).map(|p| (p, 0)).into_iter().collect();
        while let Some((assembly, i)) = way.last_mut() {
            occt_parallel::tick();
            let above = &doc.products[*assembly];
            let Some(part) = above.components.get(*i).map(|c| c.product) else {
                way.pop();
                continue;
            };
            *i += 1;
            let style = above.style;
            for kind in [ColorType::Surface, ColorType::Curve, ColorType::Generic] {
                if let Some(color) = style.color(kind).filter(|_| doc.products[part].style.color(kind).is_none()) {
                    doc.set_color(Label::Product(part), color, kind);
                }
            }
            if !style.visible {
                doc.set_visibility(Label::Product(part), false);
            }
            let style = doc.products[part].style;
            if last.insert(part, style) != Some(style) {
                way.push((part, 0));
            }
        }
    }
}

/// `DecodeColor` into a `Quantity_Color` that is yellow before.
fn decode(model: &StepModel, color: Handle<crate::entities::step_visual::Colour>) -> Result<Color> {
    Ok(Styles::decode_color(model, color)?.unwrap_or(Color::YELLOW))
}

/// The colours of a style as `SetStyle`, `SetAssemblyComponentStyle` and `ReadSHUOs` set them: that of the surface, and that
/// of the curves, for which the one of the boundary stands in.
fn decode_all(model: &StepModel, colours: &StyleColours) -> Result<(Option<ColorRgba>, Vec<Color>)> {
    let mut surface = colours.surface.map(|c| decode(model, Some(c))).transpose()?.map(ColorRgba::from);
    if colours.rendering.is_defined {
        surface = Some(colours.rendering.rgba());
    }
    let curves = [colours.boundary, colours.curve].into_iter().flatten().map(|c| decode(model, Some(c)));
    Ok((surface, curves.collect::<Result<_>>()?))
}

fn set_colours(model: &StepModel, doc: &mut Document, of: Styled, colours: &StyleColours) -> Result<()> {
    let (surface, curves) = decode_all(model, colours)?;
    if let Some(color) = surface {
        doc.set_color(of, color, ColorType::Surface);
    }
    for color in curves {
        doc.set_color(of, color, ColorType::Curve);
    }
    Ok(())
}

/// `SetAssemblyComponentStyle`: the style of a component where it lies in the whole tree.
fn set_assembly_component_style(
    model: &StepModel,
    tp: &TransientProcess,
    doc: &mut Document,
    style: Ref<ContextDependentOverRidingStyledItem>,
    factors: &StepFactors,
) -> Result<()> {
    let colours = Styles::colors(model, style.into())?;
    if !colours.is_any() {
        return Ok(());
    }
    let Some(representation) = model.cast::<ShapeRepresentation>(model[style].item_ap242) else { return Ok(()) };
    let link = tp.graph.sharings_of::<ShapeRepresentationRelationship>(model, representation).last();
    let Some(shape) = tp.shape_result(link).filter(|s| !s.is_null()) else { return Ok(()) };

    let mut location = Location::default();
    for used in tp.graph.shareds(model, style) {
        let relation = model.get::<ShapeRepresentationRelationshipWithTransformation>(used);
        let Some(transformation) = relation.and_then(|r| model.get::<ItemDefinedTransformation>(r.transformation_operator)) else {
            continue;
        };
        let axes = |item| {
            let Some(axis) = model.cast::<Axis2Placement3d>(item) else { return Ok(None) };
            make_axis2_placement(model, axis, factors)
        };
        let (Some(origin), Some(target)) = (axes(transformation.transform_item1)?, axes(transformation.transform_item2)?) else {
            continue;
        };
        let mut trsf = Trsf::default();
        trsf.set_transformation(&Ax3::from(&target), &Ax3::from(&origin));
        location = location.multiplied(&Location::new(&trsf));
    }
    let shape = shape.located(location);

    let (surface, curves) = decode_all(model, &colours)?;
    if let Some(color) = surface {
        doc.set_instance_color(&shape, ColorType::Surface, color)?;
    }
    for color in curves {
        doc.set_instance_color(&shape, ColorType::Curve, color)?;
    }
    Ok(())
}

/// `SetStyle`: the style of a part or a component, after those that it overrides.
fn set_style(
    ws: &WorkSession,
    labels: &ShapeLabels,
    doc: &mut Document,
    invisible: &BTreeSet<Ref<StyledItem>>,
    style: Ref<StyledItem>,
    factors: &StepFactors,
) -> Result<()> {
    // Styles that override each other in a ring would go on for ever.
    let mut chain = vec![style];
    let mut there = BTreeSet::from([style]);
    while let Some(over) = chain.last().and_then(|&s| ws.model.get::<OverRidingStyledItem>(s)?.over_ridden_style) {
        occt_parallel::tick();
        if !there.insert(over) {
            break;
        }
        chain.push(over);
    }
    for style in chain.into_iter().rev() {
        match ws.model.cast::<ContextDependentOverRidingStyledItem>(style) {
            Some(of_component) => set_assembly_component_style(&ws.model, &ws.tp, doc, of_component, factors)?,
            None => set_one_style(ws, labels, doc, !invisible.contains(&style), style)?,
        }
    }
    Ok(())
}

fn set_one_style(
    ws: &WorkSession,
    labels: &ShapeLabels,
    doc: &mut Document,
    visible: bool,
    style: Ref<StyledItem>,
) -> Result<()> {
    let model = &ws.model;
    let colours = Styles::colors(model, style)?;
    if !colours.is_any() && visible {
        return Ok(());
    }
    let item = model[style].item_ap242;
    if item.map_or(true, |i| StyledItemTarget::case_num(model.class_of(i)) == 0) {
        return Ok(());
    }
    let mut shape = ws.tp.shape_result(item).cloned();
    if colours.is_component {
        // The shape where the component lies.
        if let Some(sr) = find_styled_sr(model, style) {
            for usage in usages(model, &ws.tp.graph, sr) {
                if model.is_kind(usage, SpecifiedHigherUsageOccurrence::CLASS) {
                    return Ok(());
                }
                let Some(nauo) = model.cast::<NextAssemblyUsageOccurrence>(usage) else { continue };
                // The style of a component that was not read is not that of its product. OCCT throws here.
                let Some(label) = Reader::find_instance(nauo, doc, ws, labels) else { return Ok(()) };
                if let Some(there) = doc.shape_of(label) {
                    shape = Some(there);
                    break;
                }
            }
        }
    }
    let Some(shape) = shape.filter(|s| !s.is_null()) else { return Ok(()) };
    let found = doc.search_using_map(&shape, false, true);
    if let Some(label) = found {
        set_colours(model, doc, label.into(), &colours)?;
        if !visible {
            doc.set_visibility(label, false);
        }
    } else if colours.is_any() {
        for part in Children::of(&shape) {
            if let Some(label) = doc.search_using_map(&part, false, true) {
                set_colours(model, doc, label.into(), &colours)?;
            }
        }
    }
    Ok(())
}

/// `IsOverriden`. A style of a whole representation is only overridden by another one of a whole representation.
fn is_overriden(model: &StepModel, graph: &Graph, style: Ref<StyledItem>, is_root: bool) -> bool {
    graph
        .sharings_of::<OverRidingStyledItem>(model, style)
        .any(|over| !is_root || model.is_kind(model[over].item_ap242, ShapeRepresentation::CLASS))
}

/// `GetLabelFromPD`.
fn label_from_pd(pd: Ref<ProductDefinition>, doc: &Document, tp: &TransientProcess, labels: &ShapeLabels) -> Option<Label> {
    let shape = tp.shape_result(pd).filter(|s| !s.is_null())?;
    labels.seek(shape).copied().or_else(|| doc.search(shape, true))
}

/// `setSHUOintoDoc` with `findNextSHUOlevel`: the place of the style in [`Document::instance_styles`].
fn set_shuo_into_doc(
    ws: &WorkSession,
    shuo: Ref<SpecifiedHigherUsageOccurrence>,
    doc: &mut Document,
    labels: &ShapeLabels,
) -> Option<usize> {
    let model = &ws.model;
    let upper = model.cast::<NextAssemblyUsageOccurrence>(model[shuo].upper_usage)?;
    let next = model[shuo].next_usage?;
    let mut path = vec![
        Reader::find_instance(upper, doc, ws, labels)?,
        Reader::find_instance(next, doc, ws, labels)?,
    ];
    let mut there = BTreeSet::from([shuo]);
    let mut at = shuo;
    while let Some(below) = ws.tp.graph.sharings_of::<SpecifiedHigherUsageOccurrence>(model, at).next() {
        occt_parallel::tick();
        let label = model[below].next_usage.and_then(|n| Reader::find_instance(n, doc, ws, labels));
        let Some(label) = label.filter(|_| there.insert(below)) else { break };
        path.push(label);
        at = below;
    }
    doc.set_shuo(path)
}

/// `collectRepresentationItems`: the items of a representation and of all that are related to it.
fn collect_representation_items(
    model: &StepModel,
    graph: &Graph,
    representation: Ref<ShapeRepresentation>,
) -> Result<Vec<Ref<RepresentationItem>>> {
    const MOST: usize = 100_000;
    let mut items = Vec::new();
    let mut todo = vec![representation];
    let mut nb = 0;
    while let Some(representation) = todo.pop() {
        occt_parallel::tick();
        nb += 1;
        if nb > MOST {
            return Err(StepError::Limit("too many representations are related to each other".into()));
        }
        items.extend(model[representation].items.iter().flatten().copied());
        let relations = graph.typed_sharings::<RepresentationRelationship>(model, representation)?;
        let first = relations.into_iter().filter(|&r| model[r].rep1.to_any() == representation.to_any());
        let related: Vec<_> = first.filter_map(|r| model.cast::<ShapeRepresentation>(model[r].rep2)).collect();
        todo.extend(related.into_iter().rev());
    }
    Ok(items)
}
