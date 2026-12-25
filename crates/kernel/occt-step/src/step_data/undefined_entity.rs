// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_UndefinedEntity` with `Interface_UndefinedContent`: a record of a type that the reader does not know, or one
//! that could not be read, kept as it stands in the file.

use std::any::Any as StdAny;

use super::{ParamType, StepReaderData, StepWriter};
use crate::entities::{Any, EntityClass, ClassId, Entity, Ref};
use crate::error::Result;
use crate::interface::Check;

/// A record: one part for each of its types.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UndefinedEntity {
    pub records: Vec<UndefinedRecord>,
}

/// A type and what stands in its parentheses. A list inside of them is a record, too. If it has no type it gets
/// `/* (SUB) */`, which is also written.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UndefinedRecord {
    pub step_type: Box<str>,
    pub params: Vec<UndefinedParam>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum UndefinedParam {
    /// The text of the file: a number, a string with its quotes, `$`, `*`, `.T.`.
    Literal(ParamType, Box<[u8]>),
    Entity(Ref<Any>),
    List(UndefinedRecord),
}

impl UndefinedEntity {
    /// `ReadRecord`.
    pub(crate) fn read_record(data: &StepReaderData, num: i32, check: &mut Check) -> Self {
        let mut records = Vec::new();
        let mut next = num;
        while next != 0 {
            records.push(UndefinedRecord::read(data, next, check));
            next = data.next_for_complex(next);
        }
        Self { records }
    }

    pub fn is_complex(&self) -> bool {
        self.records.len() > 1
    }

    /// The type of the first part.
    pub fn step_type(&self) -> &str {
        self.records.first().map_or("", |r| &r.step_type)
    }

    /// `WriteParams`: the types and their parameters, without the parentheses round several types.
    pub(crate) fn write_params(&self, w: &mut StepWriter) -> Result<()> {
        for r in &self.records {
            w.start_entity(&r.step_type)?;
            r.write(w);
        }
        Ok(())
    }
}

impl UndefinedRecord {
    /// The parser has a limit for the depth of lists, so this goes no deeper.
    fn read(data: &StepReaderData, num: i32, check: &mut Check) -> Self {
        let nb = data.nb_params(num);
        let mut params = Vec::with_capacity(nb as usize);
        for i in 1..=nb {
            let (kind, text) = (data.param_type(num, i), data.param_value(num, i));
            params.push(match kind {
                ParamType::Ident => match data.bound_entity(data.param_number(num, i)) {
                    Some(r) => UndefinedParam::Entity(r),
                    None => {
                        check.add_fail("A reference to another entity is unresolved");
                        UndefinedParam::Literal(ParamType::Void, text.into())
                    }
                },
                ParamType::Sub if data.param_number(num, i) > 0 => {
                    UndefinedParam::List(Self::read(data, data.param_number(num, i), check))
                }
                ParamType::Text => {
                    UndefinedParam::Literal(kind, text.iter().copied().filter(|&b| b != b'\n').collect())
                }
                _ => UndefinedParam::Literal(kind, text.into()),
            });
        }
        Self { step_type: data.record_type(num).into(), params }
    }

    fn write(&self, w: &mut StepWriter) {
        for p in &self.params {
            match p {
                UndefinedParam::Literal(_, text) => w.send_string(text),
                UndefinedParam::Entity(r) => w.send_handle(Some(*r)),
                UndefinedParam::List(r) => {
                    w.open_typed_sub(&r.step_type);
                    r.write(w);
                    w.close_sub();
                }
            }
        }
    }

    fn fill_shared(&self, list: &mut Vec<Ref<Any>>) {
        for p in &self.params {
            match p {
                UndefinedParam::Literal(..) => {}
                UndefinedParam::Entity(r) => list.push(*r),
                UndefinedParam::List(r) => r.fill_shared(list),
            }
        }
    }
}

impl EntityClass for UndefinedEntity {
    const CLASS: ClassId = ClassId::UNDEFINED_ENTITY;
}

impl Entity for UndefinedEntity {
    fn class(&self) -> ClassId {
        Self::CLASS
    }
    fn as_any(&self) -> &dyn StdAny {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn StdAny {
        self
    }
    fn write_step(&self, w: &mut StepWriter) -> Result<()> {
        self.write_params(w)
    }
    fn fill_shared(&self, list: &mut Vec<Ref<Any>>) {
        self.records.iter().for_each(|r| r.fill_shared(list));
    }
}
