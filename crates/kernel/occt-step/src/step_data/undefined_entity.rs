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
        let mut room = Room { depth: DEEPEST, params: data.total_params() };
        while next != 0 {
            occt_parallel::tick();
            records.push(UndefinedRecord::read(data, next, check, &mut room));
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

/// How deep lists may lie in each other: a little more than the parser allows.
const DEEPEST: usize = 250;

/// What is left to read. After an error in the text a list may be used twice, and by lists that others use twice, so that
/// a short file could say something very long.
struct Room {
    depth: usize,
    params: usize,
}

impl UndefinedRecord {
    fn read(data: &StepReaderData, num: i32, check: &mut Check, room: &mut Room) -> Self {
        let nb = data.nb_params(num);
        let mut params = Vec::with_capacity(nb as usize);
        room.params = room.params.saturating_sub(nb as usize);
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
                ParamType::Sub if data.param_number(num, i) > 0 && room.depth > 0 && room.params > 0 => {
                    room.depth -= 1;
                    let list = Self::read(data, data.param_number(num, i), check, room);
                    room.depth += 1;
                    UndefinedParam::List(list)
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
