// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `APIHeaderSection_MakeHeader`: the header of a file that is written.
//!
//! The C++ makes a header object, changes it and puts it into the model. Here [`make_header`] fills what is missing in the
//! model, and what is to be changed is changed there: `model[model.header_entity::<FileName>()?].name = ...`.

use crate::entities::header_section::{FileDescription, FileName, FileSchema};
use crate::entities::{text, Any, Ref};
use crate::step_data::StepModel;

/// `APIHeaderSection_MakeHeader(0)` and `Apply`: puts a file description, a file name and a file schema behind the entities
/// of the header, each only if there is none yet. `time_stamp` is the time as `2026-12-25T12:00:00`; OCCT asks the clock.
pub fn make_header(model: &mut StepModel, time_stamp: &str) {
    if model.header_entity::<FileDescription>().is_none() {
        let entity = FileDescription { description: vec![text("Open CASCADE Model")], implementation_level: text("2;1") };
        put(model, |m| m.make(entity).any());
    }
    if model.header_entity::<FileName>().is_none() {
        let entity = FileName {
            name: text("Open CASCADE Shape Model"),
            time_stamp: text(time_stamp),
            author: vec![text("Author")],
            organization: vec![text("Open CASCADE")],
            preprocessor_version: text("Open CASCADE STEP processor 8.0"),
            originating_system: text("Open CASCADE 8.0"),
            authorisation: text("Unknown"),
        };
        put(model, |m| m.make(entity).any());
    }
    if model.header_entity::<FileSchema>().is_none() {
        let schema = model.parameters.write_schema.name();
        put(model, |m| m.make(FileSchema { schema_identifiers: vec![text(schema)] }).any());
    }
}

/// `AddSchemaIdentifier`: names one more schema in the header, if it is not there.
pub fn add_schema_identifier(model: &mut StepModel, name: &str) {
    if let Some(schema) = model.header_entity::<FileSchema>() {
        let names = &mut model[schema].schema_identifiers;
        if !names.iter().any(|n| n.as_deref() == Some(name)) {
            names.push(text(name));
        }
    }
}

fn put(model: &mut StepModel, make: impl FnOnce(&mut StepModel) -> Ref<Any>) {
    let r = make(model);
    model.add_header_entity(r);
}
