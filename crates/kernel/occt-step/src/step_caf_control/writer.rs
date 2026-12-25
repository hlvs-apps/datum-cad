// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl_Writer`: writes a [`Document`] into a file.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use std::collections::BTreeMap;

use super::{Document, ExternFile, Label, Style};
use crate::destep::{Parameters, StepModelType};
use crate::entities::step_basic::ProductDefinition;
use crate::entities::step_repr::{
    NextAssemblyUsageOccurrence, ProductDefinitionShape, RepresentationItem, SpecifiedHigherUsageOccurrence,
};
use crate::entities::step_visual::{PresentationStyleAssignment, StyledItem};
use crate::entities::{Any, Handle, Ref};
use crate::error::{Result, StepError};
use crate::step_construct::{ColorMap, Styles};
use crate::step_control::{self, ReturnStatus, WorkSession};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::{IndexedDataMapOfShape, Location, MapOfShape, Shape};

/// `myMapCompMDGPR`: the representation of the styles of each assembly.
type StyleMap = IndexedDataMapOfShape<Ref<Any>>;

/// What `writeSHUO` finds. In C++ these are out parameters.
#[derive(Clone)]
struct Shuo {
    top: Handle<SpecifiedHigherUsageOccurrence>,
    nauo_shape: Shape,
    relating_pd: Handle<ProductDefinition>,
    is_deepest: bool,
}

/// `SetColorMode` and the like are in the parameters that [`Writer::transfer`] gets: `write_color`, `write_name`,
/// `write_layer`.
#[derive(Default)]
pub struct Writer {
    /// `ChangeWriter`.
    pub writer: step_control::Writer,
    /// `ExternFiles`, by name. They are not written by [`Writer::write`]: the caller does that, one after the other.
    pub files: BTreeMap<String, ExternFile>,
    /// `myLabels`: the shape that was written for each label.
    labels: BTreeMap<Label, Shape>,
    /// `myLabEF`: the file of each product that is written into one of its own.
    label_files: BTreeMap<Label, String>,
    /// `myPureRefLabels`: roots that only stand for a product at some place.
    pure_ref_labels: BTreeMap<Label, Shape>,
    comp_mdgpr: StyleMap,
    /// `SetSHUOMode`.
    pub shuo_mode: bool,
    /// `SetCleanDuplicates`.
    pub clean_duplicates: bool,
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
        let roots: Vec<Label> = (0..doc.roots.len()).map(Label::Root).collect();
        self.transfer_labels(doc, &roots, parameters, mode, multi)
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
        self.transfer_into(doc, labels, mode, multi, None)
    }

    /// The protected `transfer`. `extern_file`: into the file of this name, instead of the main one.
    /// `STEPCAFControl_Writer::transfer`.
    fn transfer_into(
        &mut self,
        doc: &Document,
        labels: &[Label],
        mode: StepModelType,
        multi: Option<&str>,
        extern_file: Option<&str>,
    ) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::transfer"))
    }

    /// Writes each product into a file of its own. What comes back stands for it in the main file.
    /// `STEPCAFControl_Writer::transferExternFiles`.
    fn transfer_extern_files(
        &mut self,
        doc: &Document,
        label: Label,
        mode: StepModelType,
        labels: &mut Vec<Label>,
        factors: &StepFactors,
        prefix: &str,
    ) -> Result<Shape> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::transferExternFiles"))
    }

    /// `STEPCAFControl_Writer::writeExternRefs`.
    fn write_extern_refs(&mut self, doc: &Document, labels: &[Label]) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::writeExternRefs"))
    }

    /// `STEPCAFControl_Writer::writeColors`.
    fn write_colors(&mut self, doc: &Document, labels: &[Label]) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::writeColors"))
    }

    /// `STEPCAFControl_Writer::writeNames`.
    fn write_names(&mut self, doc: &Document, labels: &[Label]) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::writeNames"))
    }

    /// `STEPCAFControl_Writer::writeLayers`.
    fn write_layers(&mut self, doc: &Document, labels: &[Label]) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::writeLayers"))
    }

    /// `STEPCAFControl_Writer::writeSHUOs`.
    fn write_shuos(&mut self, doc: &Document, labels: &[Label]) -> Result<bool> {
        Err(StepError::NotImplemented("STEPCAFControl_Writer::writeSHUOs"))
    }

    /// `prepareUnit`.
    fn prepare_unit(&mut self, doc: &Document, factors: &mut StepFactors) {
        let unit = doc.length_unit.unwrap_or(1.);
        self.writer.ws.model.set_local_length_unit(unit);
        factors.cascade_unit = unit;
    }
}

/// The name of a label, or of what it stands for.
/// `STEPCAFControl_Writer.cxx GetLabelName`.
fn label_name(doc: &Document, label: Label) -> Result<Option<String>> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx GetLabelName"))
}

/// The items that were written for a shape, or for what is in a compound, and the location with which they were found.
/// `STEPCAFControl_Writer.cxx FindEntities`.
fn find_entities(model: &StepModel, fp: &FinderProcess, shape: &Shape) -> Result<(Vec<Ref<RepresentationItem>>, Location)> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx FindEntities"))
}

/// `STEPCAFControl_Writer.cxx getStyledItem`.
fn styled_item(
    model: &StepModel,
    shape: &Shape,
    doc: &Document,
    styles: &Styles,
    comp_mdgpr: &StyleMap,
) -> Result<Handle<StyledItem>> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx getStyledItem"))
}

/// A style that says nothing, for a component whose colour is that of its product.
/// `STEPCAFControl_Writer.cxx setDefaultInstanceColor`.
fn default_instance_color(model: &mut StepModel, style: Ref<StyledItem>) -> Result<Handle<PresentationStyleAssignment>> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx setDefaultInstanceColor"))
}

/// `done`: the shapes that have their style already.
/// `STEPCAFControl_Writer.cxx MakeSTEPStyles`.
fn make_step_styles(
    styles: &mut Styles,
    ws: &mut WorkSession,
    shape: &Shape,
    settings: &IndexedDataMapOfShape<Style>,
    over: &mut Handle<StyledItem>,
    done: &mut MapOfShape,
    comp_mdgpr: &StyleMap,
    colors: &mut ColorMap,
    doc: &Document,
    inherit: Option<&Style>,
    is_component: bool,
) -> Result<()> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx MakeSTEPStyles"))
}

/// The product definition and the link of a component. `is_relating`: the definition of the assembly, not of the component.
/// `STEPCAFControl_Writer.cxx getProDefinitionOfNAUO`.
fn pro_definition_of_nauo(
    ws: &WorkSession,
    shape: &Shape,
    is_relating: bool,
) -> Result<Option<(Ref<ProductDefinition>, Ref<NextAssemblyUsageOccurrence>)>> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx getProDefinitionOfNAUO"))
}

/// Writes the way down to one place in the tree. `path`: as in [`super::InstanceStyle`].
/// `STEPCAFControl_Writer.cxx writeSHUO`.
fn write_shuo(ws: &mut WorkSession, doc: &Document, path: &[usize]) -> Result<Option<Shuo>> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx writeSHUO"))
}

/// `STEPCAFControl_Writer.cxx createSHUOStyledItem`.
fn create_shuo_styled_item(
    ws: &mut WorkSession,
    style: &Style,
    pds: Ref<ProductDefinitionShape>,
    shape: &Shape,
    doc: &Document,
    comp_mdgpr: &mut StyleMap,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPCAFControl_Writer.cxx createSHUOStyledItem"))
}
