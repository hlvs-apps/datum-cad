// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_ExternRefs`: other files that a file refers to for the shape of a product.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_ap214::AppliedDocumentReference;
use crate::entities::step_basic::*;
use crate::entities::{Any, Handle, Ref, Text};
use crate::error::{Result, StepError};
use crate::interface::Graph;
use crate::step_control::WorkSession;
use crate::step_data::StepModel;

/// One reference. The C++ keeps a list for each of these.
#[derive(Clone, Copy, Debug, Default)]
pub struct ExternRef {
    /// An `AppliedExternalIdentificationAssignment`, or an `AppliedDocumentReference` in a file of AP214.
    pub aeia: Handle<Any>,
    pub role: Handle<Any>,
    pub format: Handle<Any>,
    pub shape: Handle<Any>,
    pub doc_type: Handle<Any>,
    pub is_ap214: bool,
    pub replace_num: i32,
    pub doc_file: Handle<Any>,
}

#[derive(Clone, Debug, Default)]
pub struct ExternRefs {
    pub refs: Vec<ExternRef>,
    shared_prpc: Handle<ProductRelatedProductCategory>,
    shared_doc_type: Handle<DocumentType>,
    shared_pdc: Handle<ProductDefinitionContext>,
    shared_pc: Handle<ProductContext>,
    /// `SetAP214APD`, `GetAP214APD`.
    pub apd: Handle<ApplicationProtocolDefinition>,
}

impl ExternRefs {
    /// `Clear`.
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Finds the references of a file. `false`: there are none.
    /// `STEPConstruct_ExternRefs::LoadExternRefs`.
    pub fn load(&mut self, ws: &WorkSession) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::LoadExternRefs"))
    }

    /// The name of the file, without a trailing blank. `num` counts from 0 on, as in the other functions.
    /// `STEPConstruct_ExternRefs::FileName`.
    pub fn file_name(&self, model: &StepModel, num: usize) -> Result<Option<String>> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::FileName"))
    }

    /// `STEPConstruct_ExternRefs::ProdDef`.
    pub fn prod_def(&self, model: &StepModel, num: usize) -> Result<Handle<ProductDefinition>> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::ProdDef"))
    }

    /// `STEPConstruct_ExternRefs::DocFile`.
    pub fn doc_file(&self, model: &StepModel, num: usize) -> Result<Handle<DocumentFile>> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::DocFile"))
    }

    /// `STEPConstruct_ExternRefs::Format`.
    pub fn format(&self, model: &StepModel, num: usize) -> Result<Text> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::Format"))
    }

    /// Makes a reference. What comes back is its number.
    /// `STEPConstruct_ExternRefs::AddExternRef`.
    pub fn add(&mut self, model: &mut StepModel, file_name: &str, pd: Ref<ProductDefinition>, format: &str) -> Result<usize> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::AddExternRef"))
    }

    /// Makes what all references share.
    /// `STEPConstruct_ExternRefs::checkAP214Shared`.
    pub fn check_ap214_shared(&mut self, model: &mut StepModel) -> Result<()> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::checkAP214Shared"))
    }

    /// Puts a reference into the model.
    /// `STEPConstruct_ExternRefs::WriteExternRefs`.
    pub fn write(&self, model: &mut StepModel, num: usize) -> Result<i32> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::WriteExternRefs"))
    }

    /// `STEPConstruct_ExternRefs::addAP214ExterRef`.
    fn add_ap214(
        &mut self,
        model: &mut StepModel,
        adr: Ref<AppliedDocumentReference>,
        pd: Ref<ProductDefinition>,
        df: Ref<DocumentFile>,
        file_name: &str,
    ) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ExternRefs::addAP214ExterRef"))
    }
}

/// `STEPConstruct_ExternRefs.cxx findPDWADandExcludeExcess`.
fn find_pdwad_and_exclude_excess(
    model: &StepModel,
    adr: Ref<AppliedDocumentReference>,
    seq_of_pdwad: &mut Vec<Ref<Any>>,
    graph: &Graph,
) -> Result<Handle<ProductDefinitionWithAssociatedDocuments>> {
    Err(StepError::NotImplemented("STEPConstruct_ExternRefs.cxx findPDWADandExcludeExcess"))
}
