// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_StepReaderTool` with `Interface_FileReaderTool`: makes the entities of the records.

use super::{ReadCx, StepModel, StepReaderData, UndefinedEntity};
use crate::entities::{Any, ClassId, Ref};
use crate::error::Result;
use crate::interface::{Check, ReportEntity};

/// Reads the records of a file into a model. The entities get their places first, all of them empty, because each may
/// refer to any other; then each one is filled.
pub(crate) struct StepReaderTool<'a> {
    pub data: &'a mut StepReaderData,
    pub model: &'a mut StepModel,
}

impl StepReaderTool<'_> {
    pub fn load(&mut self) -> Result<()> {
        self.prepare_header();
        // `Prepare`: the references, then `SetEntities`.
        self.data.set_entity_numbers()?;
        let mut num = 0;
        loop {
            occt_parallel::tick();
            num = self.data.find_next_record(num);
            if num == 0 {
                break;
            }
            self.bind(num);
        }
        self.begin_read();
        self.load_entities();
        self.end_read();
        Ok(())
    }

    fn bind(&mut self, num: i32) {
        let known = self.data.recognize(num).and_then(|c| self.model.make_empty(c));
        let entity = known.unwrap_or_else(|| self.model.place_undefined(UndefinedEntity::default()));
        self.data.bind_entity(num, Some(entity));
    }

    fn prepare_header(&mut self) {
        let mut num = 0;
        loop {
            occt_parallel::tick();
            num = self.data.find_next_header_record(num);
            if num == 0 {
                break;
            }
            self.bind(num);
        }
    }

    /// `AnalyseRecord`: fills entity `r` from record `num`.
    fn analyse_record(&mut self, num: i32, r: Ref<Any>, check: &mut Check) {
        if self.model.class_of(r) == ClassId::UNDEFINED_ENTITY {
            let entity = UndefinedEntity::read_record(self.data, num, check);
            self.model.put_back(r, Box::new(entity));
            return;
        }
        let mut entity = self.model.take(r);
        entity.read_step(&mut ReadCx { data: self.data, model: self.model, check }, num);
        self.model.put_back(r, entity);
    }

    /// The entities of the header.
    fn begin_read(&mut self) {
        self.model.clear_header();
        self.model.global_check = std::mem::take(&mut self.data.check);
        let mut num = 0;
        loop {
            occt_parallel::tick();
            num = self.data.find_next_header_record(num);
            let Some(r) = self.data.bound_entity(num) else { break };
            let mut check = Check::new(Some(r));
            self.analyse_record(num, r, &mut check);
            if self.model.class_of(r) == ClassId::UNDEFINED_ENTITY {
                check.add_warning(format!("Header Entity not Recognized, StepType: {}", self.data.record_type(num)));
            }
            self.model.global_check.get_messages(&check);
            self.model.add_header_entity(r);
        }
    }

    /// `LoadModel` and `LoadedEntity`: what cannot be read as it should is kept beside the entity as it stands in the file.
    fn load_entities(&mut self) {
        let mut reports: Vec<ReportEntity> = Vec::new();
        let mut num = 0;
        loop {
            occt_parallel::tick();
            num = self.data.find_next_record(num);
            let Some(r) = self.data.bound_entity(num) else { break };
            let mut check = Check::new(Some(r));
            self.analyse_record(num, r, &mut check);
            self.model.add_entity(r);
            let unknown = self.model.class_of(r) == ClassId::UNDEFINED_ENTITY;
            if check.is_empty() && !unknown {
                continue;
            }
            let mut content = None;
            if check.has_failed() {
                let undefined = UndefinedEntity::read_record(self.data, num, &mut check);
                content = Some(self.model.place_undefined(undefined));
            }
            reports.push(ReportEntity { check, concerned: r, content });
        }
        for report in reports {
            self.model.set_report_entity(report);
        }
    }

    /// The numbers that the entities have in the file.
    fn end_read(&mut self) {
        let mut num = 0;
        loop {
            occt_parallel::tick();
            num = self.data.find_next_record(num);
            let Some(r) = self.data.bound_entity(num) else { break };
            self.model.set_ident_label(r, self.data.record_ident(num));
        }
    }
}
