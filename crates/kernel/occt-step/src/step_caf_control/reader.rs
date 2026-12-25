// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl_Reader`: reads a file into a [`Document`].
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use std::collections::BTreeMap;

use super::{Document, ExternFile, Label};
use crate::destep::Parameters;
use crate::entities::step_basic::{Product, ProductDefinition};
use crate::entities::step_repr::{NextAssemblyUsageOccurrence, RepresentationItem, SpecifiedHigherUsageOccurrence};
use crate::entities::step_shape::{ConnectedFaceSet, ShapeRepresentation};
use crate::entities::step_visual::{ContextDependentOverRidingStyledItem, StyledItem};
use crate::entities::{Handle, Ref};
use crate::error::{Result, StepError};
use crate::interface::Graph;
use crate::step_construct::Styles;
use crate::step_control::{self, WorkSession};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::{IndexedDataMapOfShape, MapOfShape, Shape};

/// `ShapeLabelMap`.
type ShapeLabels = IndexedDataMapOfShape<Label>;
/// `ShapePDMap`: the product of each shape of the file.
type ShapeProducts = IndexedDataMapOfShape<Ref<ProductDefinition>>;
/// `PDFileMap`: the products of the file, each with its file in [`Reader::files`] if its shape is not in this one.
type PdFiles = BTreeMap<Ref<ProductDefinition>, Option<String>>;

/// `SetColorMode` and the like are in the parameters that [`Reader::read`] gets: `read_color`, `read_name`, `read_layer`,
/// `read_subshape_names`.
#[derive(Default)]
pub struct Reader {
    /// `ChangeReader`.
    pub reader: step_control::Reader,
    /// `ExternFiles`, by name.
    pub files: BTreeMap<String, ExternFile>,
    /// `GetShapeLabelMap`.
    pub shape_labels: ShapeLabels,
    /// `SetSHUOMode`.
    pub shuo_mode: bool,
}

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
        Ok(self.transfer_root(None, doc, false)?.is_some())
    }

    /// `TransferOneRoot`: `num` from 1 on.
    pub fn transfer_one_root(&mut self, num: usize, doc: &mut Document) -> Result<bool> {
        Ok(self.transfer_root(Some(num), doc, false)?.is_some())
    }

    /// The protected `Transfer`: one root or all. The labels of what was added.
    /// `STEPCAFControl_Reader::Transfer`.
    fn transfer_root(&mut self, num: Option<usize>, doc: &mut Document, as_one: bool) -> Result<Option<Vec<Label>>> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::Transfer"))
    }

    /// The label of a component. `None`: its product was not translated.
    /// `STEPCAFControl_Reader::FindInstance`.
    pub fn find_instance(
        nauo: Ref<NextAssemblyUsageOccurrence>,
        doc: &Document,
        ws: &WorkSession,
        labels: &ShapeLabels,
    ) -> Result<Option<Label>> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::FindInstance"))
    }

    /// Adds a shape and, if it is an assembly, its components.
    /// `STEPCAFControl_Reader::AddShape`.
    fn add_shape(
        &mut self,
        shape: &Shape,
        doc: &mut Document,
        new_shapes: &MapOfShape,
        products: &ShapeProducts,
        files: &PdFiles,
    ) -> Result<Label> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::AddShape"))
    }

    /// Notes that a shape is in another file.
    /// `STEPCAFControl_Reader::ReadExternFile`.
    fn read_extern_file(&mut self, file: &str, doc: &mut Document) -> Result<String> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ReadExternFile"))
    }

    /// `STEPCAFControl_Reader::ReadColors`.
    fn read_colors(&self, doc: &mut Document, factors: &StepFactors) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ReadColors"))
    }

    /// `STEPCAFControl_Reader::ReadNames`.
    fn read_names(&self, doc: &mut Document, files: &PdFiles) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ReadNames"))
    }

    /// `STEPCAFControl_Reader::ReadLayers`.
    fn read_layers(&self, doc: &mut Document) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ReadLayers"))
    }

    /// `STEPCAFControl_Reader::ReadSHUOs`.
    fn read_shuos(&self, doc: &mut Document, files: &PdFiles) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ReadSHUOs"))
    }

    /// The label of an item's shape with the name of the item. `None`: it has no shape.
    /// `STEPCAFControl_Reader::SettleShapeData`.
    fn settle_shape_data(&self, item: Ref<RepresentationItem>, label: Label, doc: &mut Document) -> Result<Option<Label>> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::SettleShapeData"))
    }

    /// Adds the parts of all shapes that have a name of their own (`read_subshape_names`).
    /// `STEPCAFControl_Reader::ExpandSubShapes`.
    fn expand_sub_shapes(&self, doc: &mut Document, products: &ShapeProducts) -> Result<()> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ExpandSubShapes"))
    }

    /// `STEPCAFControl_Reader::ExpandManifoldSolidBrep`.
    fn expand_manifold_solid_brep(&self, label: Label, item: Ref<RepresentationItem>, doc: &mut Document) -> Result<()> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ExpandManifoldSolidBrep"))
    }

    /// `STEPCAFControl_Reader::ExpandSBSM`.
    fn expand_sbsm(&self, label: Label, item: Ref<RepresentationItem>, doc: &mut Document) -> Result<()> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ExpandSBSM"))
    }

    /// `STEPCAFControl_Reader::ExpandShell`.
    fn expand_shell(&self, shell: Ref<ConnectedFaceSet>, label: Label, doc: &mut Document) -> Result<()> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::ExpandShell"))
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

    /// `STEPCAFControl_Reader::getShapeLabelFromProductDefinition`.
    fn label_from_product_definition(&self, pd: Ref<ProductDefinition>, doc: &Document) -> Result<Option<Label>> {
        Err(StepError::NotImplemented("STEPCAFControl_Reader::getShapeLabelFromProductDefinition"))
    }
}

/// The shape and, if it is a compound, what is in it.
/// `STEPCAFControl_Reader.cxx FillShapesMap`.
fn fill_shapes_map(shape: &Shape, map: &mut MapOfShape) -> Result<()> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx FillShapesMap"))
}

/// The representation for whose shape a style is.
/// `STEPCAFControl_Reader.cxx findStyledSR`.
fn find_styled_sr(model: &StepModel, style: Ref<StyledItem>) -> Result<Handle<ShapeRepresentation>> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx findStyledSR"))
}

/// Gives the components of an assembly its colour, where they have none.
/// `STEPCAFControl_Reader.cxx propagateColorToParts`.
fn propagate_color_to_parts(doc: &mut Document, root: Label) -> Result<()> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx propagateColorToParts"))
}

/// `STEPCAFControl_Reader.cxx SetAssemblyComponentStyle`.
fn set_assembly_component_style(
    model: &StepModel,
    tp: &TransientProcess,
    doc: &mut Document,
    styles: &Styles,
    style: Ref<ContextDependentOverRidingStyledItem>,
    factors: &StepFactors,
) -> Result<()> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx SetAssemblyComponentStyle"))
}

/// `STEPCAFControl_Reader.cxx SetStyle`.
fn set_style(
    ws: &WorkSession,
    labels: &ShapeLabels,
    doc: &mut Document,
    styles: &Styles,
    invisible: &[Ref<StyledItem>],
    style: Ref<StyledItem>,
    factors: &StepFactors,
) -> Result<()> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx SetStyle"))
}

/// `STEPCAFControl_Reader.cxx IsOverriden`.
fn is_overriden(model: &StepModel, graph: &Graph, style: Ref<StyledItem>, is_root: bool) -> Result<bool> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx IsOverriden"))
}

/// `STEPCAFControl_Reader.cxx GetLabelFromPD`.
fn label_from_pd(
    pd: Ref<ProductDefinition>,
    doc: &Document,
    tp: &TransientProcess,
    files: &PdFiles,
    labels: &ShapeLabels,
) -> Result<Option<Label>> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx GetLabelFromPD"))
}

/// The labels from the top down; `false`: one of them is missing.
/// `STEPCAFControl_Reader.cxx findNextSHUOlevel`.
fn find_next_shuo_level(
    ws: &WorkSession,
    shuo: Ref<SpecifiedHigherUsageOccurrence>,
    doc: &Document,
    files: &PdFiles,
    labels: &ShapeLabels,
    found: &mut Vec<Label>,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx findNextSHUOlevel"))
}

/// The place of the style in [`Document::instance_styles`].
/// `STEPCAFControl_Reader.cxx setSHUOintoDoc`.
fn set_shuo_into_doc(
    ws: &WorkSession,
    shuo: Ref<SpecifiedHigherUsageOccurrence>,
    doc: &mut Document,
    files: &PdFiles,
    labels: &ShapeLabels,
) -> Result<Option<usize>> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx setSHUOintoDoc"))
}

/// `STEPCAFControl_Reader.cxx getShapeLabel`.
fn shape_label(item: Ref<RepresentationItem>, ws: &WorkSession, doc: &Document) -> Result<Option<Label>> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx getShapeLabel"))
}

/// The items of a representation and of all that are related to it.
/// `STEPCAFControl_Reader.cxx collectRepresentationItems`.
fn collect_representation_items(
    model: &StepModel,
    graph: &Graph,
    representation: Ref<ShapeRepresentation>,
    items: &mut Vec<Ref<RepresentationItem>>,
) -> Result<()> {
    Err(StepError::NotImplemented("STEPCAFControl_Reader.cxx collectRepresentationItems"))
}
