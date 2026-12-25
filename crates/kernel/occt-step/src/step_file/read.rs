// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepFile_Read.cxx`.

use super::parser::parse;
use super::read_data::ReadData;
use super::scanner::Scanner;
use crate::error::Result;
use crate::step_data::{StepModel, StepReaderTool};

/// Reads the text of a STEP file into `model`. What is wrong with single entities or with the file stands in the model
/// afterwards; it is only an error if nothing could be read.
pub fn step_file_read(text: Vec<u8>, model: &mut StepModel) -> Result<()> {
    let mut data = ReadData::new(text)?;
    let text = data.take_text();
    data.put_text_back(text.clone());
    parse(&mut Scanner::new(&text), &mut data)?;
    drop(text);
    let mut data = data.into_reader_data(model.parameters.read_code_page);
    StepReaderTool { data: &mut data, model }.load()
}
