// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_StepWriter`: writes a model as the text of a STEP file, in lines of at most 72 characters.
//!
//! Scopes and short names are not ported: nothing in OCCT turns them on.

use std::collections::BTreeMap;
use std::io::Write as _;

use super::text::clean_text_for_send;
use super::{MemberKind, SelectMember, StepModel, UndefinedEntity};
use crate::entities::{Any, ClassId, Coords, Handle, Logical, Ref, Text};
use crate::error::{Result, StepError};
use crate::interface::{write_real, Check, LineBuffer};

/// The most characters in a line.
const STEP_LONG: usize = 72;

pub struct StepWriter<'a> {
    model: &'a StepModel,
    out: Vec<u8>,
    line: LineBuffer,
    /// Inside of a section.
    in_section: bool,
    /// The next parameter is the first one: no comma before it.
    first: bool,
    /// A part of a record of several types was begun.
    mult: bool,
    comment: bool,
    /// The depth of parentheses.
    level: usize,
    /// The entity that is being written.
    num: i32,
    checks: BTreeMap<i32, Check>,
}

impl<'a> StepWriter<'a> {
    pub fn new(model: &'a StepModel) -> Self {
        Self {
            model,
            out: Vec::new(),
            line: LineBuffer::new(STEP_LONG),
            in_section: false,
            first: true,
            mult: false,
            comment: false,
            level: 0,
            num: 0,
            checks: BTreeMap::new(),
        }
    }

    pub fn model(&self) -> &'a StepModel {
        self.model
    }

    /// The text (`Print`), and what went wrong with single entities, by their numbers (`CheckList`).
    pub fn finish(self) -> (Vec<u8>, BTreeMap<i32, Check>) {
        (self.out, self.checks)
    }

    fn put_line(&mut self, text: &str) {
        self.out.extend_from_slice(text.as_bytes());
        self.out.push(b'\n');
    }

    // ---- sections ----

    /// `SendModel`: the whole file.
    pub fn send_model(&mut self) -> Result<()> {
        self.put_line("ISO-10303-21;");
        self.send_header()?;
        self.new_line(false);
        self.put_line("DATA;");
        self.in_section = true;
        let model = self.model;
        if model.global_check.has_failed() {
            self.set_comment(true);
            self.send_comment("GLOBAL FAIL MESSAGES,  recorded at Read time :");
            for f in &model.global_check.fails {
                self.send_comment(f);
            }
            self.set_comment(false);
            self.new_line(false);
        }
        for num in 1..=model.nb_entities() {
            self.send_entity(num)?;
        }
        self.end_section();
        self.new_line(false);
        self.put_line("END-ISO-10303-21;");
        Ok(())
    }

    /// The header alone (`SendModel` with `headeronly`).
    pub fn send_header(&mut self) -> Result<()> {
        self.new_line(false);
        self.put_line("HEADER;");
        self.in_section = true;
        self.num = 0;
        for &r in self.model.header() {
            self.send_content(r)?;
        }
        self.end_section();
        Ok(())
    }

    fn end_section(&mut self) {
        self.put_line("ENDSEC;");
        self.in_section = false;
    }

    // ---- entities ----

    /// The types and parameters of an entity, up to the semicolon.
    fn send_content(&mut self, r: Ref<Any>) -> Result<()> {
        let (class, entity) = (self.model.class_of(r), self.model.entity(r));
        let complex = if class == ClassId::UNDEFINED_ENTITY {
            self.model.get::<UndefinedEntity>(r).is_some_and(UndefinedEntity::is_complex)
        } else {
            match class.info() {
                Some(i) if i.written => i.complex,
                // The protocol does not know the class.
                _ => return Ok(()),
            }
        };
        if complex {
            self.add_string(b"( ", 2);
        } else if class != ClassId::UNDEFINED_ENTITY {
            self.start_entity(class.step_type())?;
        }
        entity.write_step(self)?;
        if complex {
            self.add_string(b") ", 2);
        }
        self.end_entity()
    }

    fn send_entity(&mut self, num: i32) -> Result<()> {
        let Some(r) = self.model.value(num) else { return Ok(()) };
        self.line.clear();
        self.line.add(format!("#{num} = ").as_bytes());
        self.mult = false;
        self.num = num;
        if !self.model.is_redefined_content(num) {
            return self.send_content(r);
        }
        // What stood in the file, and why it could not be read, as comments.
        let model = self.model;
        let Some(report) = model.report_entity(num) else { return Ok(()) };
        let undefined = model.get::<UndefinedEntity>(report.content);
        let check = self.checks.entry(num).or_default();
        match undefined {
            None => {
                check.add_fail("Erroneous Entity, Content lost");
                self.start_entity("!?LOST_DATA")?;
            }
            Some(u) => {
                check.add_warning("Erroneous Entity, equivalent content");
                if u.is_complex() {
                    self.add_string(b" (", 2);
                }
                u.write_params(self)?;
                if u.is_complex() {
                    self.add_string(b") ", 2);
                }
            }
        }
        self.end_entity()?;
        self.new_line(false);
        self.set_comment(true);
        if undefined.is_none() {
            self.send_comment("   ERRONEOUS ENTITY, DATA LOST");
        }
        self.send_comment("On Entity above, Fail Messages recorded at Read time :");
        for f in &report.check.fails {
            self.send_comment(f);
        }
        self.set_comment(false);
        self.new_line(false);
        Ok(())
    }

    // ---- lines ----

    /// Ends the line. An empty line only counts if `even_empty`.
    pub fn new_line(&mut self, even_empty: bool) {
        if even_empty || self.line.len() > 0 {
            self.line.move_to(&mut self.out);
        }
        self.line.set_initial(self.level * 2);
        self.line.clear();
    }

    /// The line may be torn here when it gets too long.
    pub fn join_last(&mut self) {
        self.line.set_keep();
    }

    fn set_comment(&mut self, on: bool) {
        if on && !self.comment {
            self.add_string(b"  /*  ", 20);
        }
        if !on && self.comment {
            self.add_string(b"  */", 0);
        }
        self.comment = on;
    }

    fn send_comment(&mut self, text: &str) {
        self.add_string(text.as_bytes(), 0);
    }

    fn flush(&mut self, required: usize) {
        self.line.move_to(&mut self.out);
        let indent = self.level * 2;
        self.line.set_initial(if indent < STEP_LONG && indent + required <= STEP_LONG { indent } else { 0 });
    }

    /// `AddString`: adds a text, on a new line if it does not fit with `more` characters behind it. Only a text longer than
    /// a line is torn.
    fn add_string(&mut self, text: &[u8], more: usize) {
        if text.len() + more <= STEP_LONG {
            while !self.line.can_get(text.len() + more) {
                self.flush(text.len() + more);
            }
            self.line.add(text);
            return;
        }
        let mut rest = text;
        while !rest.is_empty() {
            let need = if rest.len() + more <= STEP_LONG { rest.len() + more } else { 0 };
            if self.line.can_get(rest.len() + more) {
                self.line.add(rest);
                return;
            }
            let room = STEP_LONG.saturating_sub(self.line.len());
            if room == 0 || (need > 0 && room < need) {
                self.flush(need);
                continue;
            }
            // The indent is not counted, so the line may have less room than that. What does not fit is lost, as in OCCT.
            let (piece, after) = rest.split_at(rest.len().min(room));
            self.line.add(piece);
            rest = after;
            if !rest.is_empty() {
                let need = if rest.len() + more <= STEP_LONG { rest.len() + more } else { 0 };
                self.flush(need);
            }
        }
    }

    // ---- the parts of a record ----

    /// `StartEntity`: a type and its opening parenthesis. The second type of a record closes the first one.
    pub fn start_entity(&mut self, step_type: &str) -> Result<()> {
        if step_type.is_empty() {
            return Ok(());
        }
        if self.mult {
            if self.level != 1 {
                return Err(StepError::raised("StepWriter : StartEntity"));
            }
            self.add_string(b")", 0);
            self.add_string(b" ", 1);
        }
        self.mult = true;
        self.add_string(step_type.as_bytes(), 0);
        self.level = 0;
        self.line.set_initial(0);
        self.first = true;
        self.open_sub();
        Ok(())
    }

    fn end_entity(&mut self) -> Result<()> {
        if self.level != 1 {
            return Err(StepError::raised("StepWriter : EndEntity"));
        }
        self.add_string(b");", 0);
        self.level = 0;
        self.new_line(false);
        self.mult = false;
        Ok(())
    }

    fn add_param(&mut self) {
        if !self.first {
            self.add_string(b",", 0);
        }
        self.first = false;
    }

    pub fn open_sub(&mut self) {
        self.open_typed_sub("");
    }

    /// Opens a list with a type before it.
    pub fn open_typed_sub(&mut self, sub_type: &str) {
        self.add_param();
        if !sub_type.is_empty() {
            self.add_string(sub_type.as_bytes(), 0);
        }
        self.add_string(b"(", 0);
        self.first = true;
        self.level += 1;
    }

    pub fn close_sub(&mut self) {
        self.add_string(b")", 0);
        self.first = false;
        self.level = self.level.saturating_sub(1);
    }

    pub fn send_integer(&mut self, value: i32) {
        self.add_param();
        let mut text = [0u8; 12];
        let mut rest = &mut text[..];
        // The longest number has 11 characters.
        let _ = write!(rest, "{value}");
        let len = 12 - rest.len();
        self.add_string(&text[..len], 0);
    }

    pub fn send_real(&mut self, value: f64) {
        self.add_param();
        let mut text = [0u8; 32];
        let len = write_real(value, &mut text);
        self.add_string(&text[..len], 0);
    }

    pub fn send_coords(&mut self, value: &Coords) {
        self.open_sub();
        value.as_slice().iter().for_each(|&x| self.send_real(x));
        self.close_sub();
    }

    /// A string between quotes. A long one is torn at a blank, a backslash or an underline, if it has any.
    pub fn send_text(&mut self, value: &Text) {
        let Some(value) = value else {
            self.send_handle(None);
            return;
        };
        self.add_param();
        let mut text = Vec::with_capacity(value.len() + 2);
        text.push(b'\'');
        clean_text_for_send(value.as_bytes(), &mut text);
        text.push(b'\'');
        if self.line.can_get(text.len()) {
            self.add_string(&text, 0);
            return;
        }
        self.line.move_to(&mut self.out);
        let indent = self.level * 2;
        self.line.set_initial(if indent + text.len() <= STEP_LONG { indent } else { 0 });
        if self.line.can_get(text.len()) {
            self.add_string(&text, 0);
            return;
        }
        let mut rest = &text[..];
        while rest.len() > STEP_LONG {
            let head = &rest[..STEP_LONG];
            let stop = [b' ', b'\\', b'_'].iter().find_map(|c| head.iter().rposition(|b| b == c)).map_or(STEP_LONG, |i| i + 1);
            self.out.extend_from_slice(&rest[..stop]);
            self.out.push(b'\n');
            rest = &rest[stop..];
        }
        if !rest.is_empty() {
            self.line.add(rest);
            self.line.freeze_initial();
        }
    }

    /// `Send` of a handle: the number of an entity, or a value that is not on the list of the model.
    pub fn send_handle(&mut self, value: Handle<Any>) {
        let Some(r) = value else {
            self.fail("Null Reference");
            self.send_undef();
            self.set_comment(true);
            self.send_comment(" NUL REF ");
            self.set_comment(false);
            return;
        };
        let num = self.model.number(r);
        if num != 0 {
            self.add_param();
            self.add_string(format!("#{num}").as_bytes(), 0);
        } else if let Some(m) = self.model.get::<SelectMember>(r) {
            self.send_select(m);
        } else {
            self.unknown_reference();
        }
    }

    fn fail(&mut self, text: &str) {
        self.checks.entry(self.num).or_default().add_fail(text);
    }

    pub(crate) fn unknown_reference(&mut self) {
        self.fail("UnknownReference");
        self.send_undef();
        self.set_comment(true);
        self.send_comment(" UNKNOWN REF ");
        self.set_comment(false);
    }

    /// `SendSelect`: a value, with its name around it if it has one.
    fn send_select(&mut self, m: &SelectMember) {
        if m.has_name() {
            self.open_typed_sub(m.name());
        }
        match m.kind() {
            MemberKind::None => self.send_undef(),
            MemberKind::Integer => self.send_integer(m.int()),
            MemberKind::Boolean => self.send_boolean(m.boolean()),
            MemberKind::Logical => self.send_logical(m.logical()),
            MemberKind::Enum => self.send_enum(m.enum_text()),
            MemberKind::Real => self.send_real(m.real()),
            MemberKind::String => self.send_text(&Some(m.string().into())),
            MemberKind::Any => {
                self.open_sub();
                m.reals().iter().for_each(|&x| self.send_real(x));
                self.close_sub();
            }
        }
        if m.has_name() {
            self.close_sub();
        }
    }

    pub fn send_boolean(&mut self, value: bool) {
        self.send_string(if value { b".T." } else { b".F." });
    }

    pub fn send_logical(&mut self, value: Logical) {
        self.send_string(match value {
            Logical::True => b".T.",
            Logical::False => b".F.",
            Logical::Unknown => b".U.",
        });
    }

    /// `SendString`: a text as it is, without quotes.
    pub fn send_string(&mut self, value: &[u8]) {
        self.add_param();
        self.add_string(value, 0);
    }

    /// The word of an enumeration, with or without its points.
    pub fn send_enum(&mut self, value: &str) {
        if value.is_empty() || value == "$" {
            self.send_undef();
            return;
        }
        self.add_param();
        let before = if value.starts_with('.') { "" } else { "." };
        let after = if value.ends_with('.') && value.len() > 1 { "" } else { "." };
        self.add_string(format!("{before}{value}{after}").as_bytes(), 2);
    }

    pub fn send_undef(&mut self) {
        self.send_string(b"$");
    }

    pub fn send_derived(&mut self) {
        self.send_string(b"*");
    }
}
