// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_Writer`: translates shapes into a model and writes it.

use std::collections::BTreeMap;

use super::{ActorWrite, ReturnStatus, WorkSession};
use crate::api_header_section::make_header;
use crate::destep::{Parameters, StepModelType};
use crate::error::{Result, StepError};
use crate::interface::Check;
use crate::step_construct::ContextTool;
use crate::step_data::{StepModel, StepWriter};
use crate::step_tidy;
use crate::transfer::{Binder, ShapeProcessor};
use occt_shapeanalysis::shape_extend::HMessages;
use occt_shapeupgrade::RemoveLocations;
use occt_topo::{Shape, ShapeEnum};

#[derive(Default)]
pub struct Writer {
    pub ws: WorkSession,
    pub actor: ActorWrite,
    /// What stands in the header as the time: `2026-12-25T12:00:00`. OCCT asks the clock, this crate does not.
    pub time_stamp: String,
    /// What went wrong with single entities when the text was made last, by their numbers (`WS()->LastRunCheckList()`).
    pub checks: BTreeMap<i32, Check>,
}

impl Writer {
    /// `Model(true)`: begins a new file. Products are counted from 1 on again; OCCT counts on for as long as the program
    /// runs.
    pub fn new_model(&mut self, parameters: Parameters) -> &mut StepModel {
        self.ws = WorkSession::new(parameters);
        self.actor.context = ContextTool::default();
        &mut self.ws.model
    }

    /// `STEPControl_Writer::Transfer`: translates a shape into the model. `parameters` become those of the model. What went
    /// wrong with single faces is in the messages of `ws.fp`. The graph of the session is not computed.
    pub fn transfer(&mut self, shape: &Shape, mode: StepModelType, parameters: &Parameters) -> Result<ReturnStatus> {
        if matches!(mode, StepModelType::BrepWithVoids | StepModelType::FacetedBrepAndBrepWithVoids | StepModelType::Hybrid) {
            return Ok(ReturnStatus::Error);
        }
        let WorkSession { model, fp, .. } = &mut self.ws;
        model.set_local_length_unit(model.local_length_unit());
        model.parameters.clone_from(parameters);
        make_header(model, &self.time_stamp);
        self.actor.group_mode = parameters.write_assembly;
        self.actor.mode = mode;
        if shape.is_null() {
            return Ok(ReturnStatus::Void);
        }

        // `STEPControl_Controller::TransferWriteShape`. Without locations it can be seen which solids share a face.
        let mut placed = RemoveLocations::new();
        let mut start = shape.clone();
        if parameters.write_nonmanifold {
            placed.set_remove_level(ShapeEnum::Compound);
            placed.remove(shape)?;
            start = placed.result().clone();
        }
        let actor = &mut self.actor;
        let done = fp.transferring(&start, |fp| match actor.recognize(&start)? {
            true => actor.transfer(model, &start, fp),
            false => Ok(None),
        });
        match done {
            Err(StepError::Raised(_)) => return Ok(ReturnStatus::Fail),
            done => done?,
        };
        let mut status = ReturnStatus::Fail;
        for entity in fp.find(&start).iter().flat_map(|b| Binder::transients(b)) {
            model.add_with_refs(entity);
            status = ReturnStatus::Done;
        }
        ShapeProcessor::merge_shape_transfer_info(fp, placed.modified_shapes(), &HMessages::new())?;
        Ok(status)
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
        self.checks = checks;
        Ok((text, if failed { ReturnStatus::Error } else { ReturnStatus::Done }))
    }

    /// `Write`.
    pub fn write(&mut self, path: &str) -> Result<ReturnStatus> {
        let (text, status) = self.write_text()?;
        std::fs::write(path, text).map_err(|e| StepError::File(format!("{path}: {e}")))?;
        Ok(status)
    }
}
