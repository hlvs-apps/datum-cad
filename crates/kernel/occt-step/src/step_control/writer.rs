// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_Writer`: translates shapes into a model and writes it.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{ActorWrite, ReturnStatus, WorkSession};
use crate::api_header_section::make_header;
use crate::destep::{Parameters, StepModelType};
use crate::error::{Result, StepError};
use crate::step_data::{StepModel, StepWriter};
use crate::step_tidy;
use occt_topo::Shape;

#[derive(Default)]
pub struct Writer {
    pub ws: WorkSession,
    pub actor: ActorWrite,
    /// What stands in the header as the time: `2026-12-25T12:00:00`. OCCT asks the clock, this crate does not.
    pub time_stamp: String,
}

impl Writer {
    /// `Model(true)`: begins a new file.
    pub fn new_model(&mut self, parameters: Parameters) -> &mut StepModel {
        self.ws = WorkSession::new(parameters);
        &mut self.ws.model
    }

    /// Translates a shape into the model. `parameters` become those of the model.
    /// `STEPControl_Writer::Transfer`.
    pub fn transfer(&mut self, shape: &Shape, mode: StepModelType, parameters: &Parameters) -> Result<ReturnStatus> {
        Err(StepError::NotImplemented("STEPControl_Writer::Transfer"))
    }

    /// `CleanDuplicateEntities`: equal points, directions, lines and so on become one.
    pub fn clean_duplicate_entities(&mut self) {
        step_tidy::clean_duplicates(&mut self.ws.model);
    }

    /// `WriteStream`: the text of the file, and `Error` if some of its entities are not as they should be. OCCT makes a
    /// header that is missing only after the text was made, so it is missing there, too.
    pub fn write_text(&mut self) -> Result<(Vec<u8>, ReturnStatus)> {
        make_header(&mut self.ws.model, &self.time_stamp);
        let mut writer = StepWriter::new(&self.ws.model);
        writer.send_model()?;
        let (text, checks) = writer.finish();
        let failed = checks.values().any(|c| c.has_failed());
        Ok((text, if failed { ReturnStatus::Error } else { ReturnStatus::Done }))
    }

    /// `Write`.
    pub fn write(&mut self, path: &str) -> Result<ReturnStatus> {
        let (text, status) = self.write_text()?;
        std::fs::write(path, text).map_err(|e| StepError::File(format!("{path}: {e}")))?;
        Ok(status)
    }
}
