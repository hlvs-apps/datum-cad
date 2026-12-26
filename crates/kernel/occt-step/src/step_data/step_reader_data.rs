// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_StepReaderData` with `Interface_FileReaderData` and `Interface_FileParameter`: the records of a file, still as
//! text, and how the parameters of a record are read.
//!
//! Records and parameters are counted from 1. A list inside a record is a record of its own that stands before it.

use std::collections::HashMap;

use super::text::clean_text;
use super::{CodePage, MemberClass, MemberKind, SelectMember, StepModel};
use crate::entities::{Any, EntityClass, ClassId, EnumText, Grid, Handle, Logical, Ref, SelectType, Text};
use crate::error::{Result, StepError};
use crate::interface::Check;

/// `Interface_ParamType`: what a parameter is, as the scanner sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParamType {
    Misc,
    Integer,
    Real,
    Ident,
    Void,
    Text,
    Enum,
    Logical,
    Sub,
    Hexa,
    Binary,
}

/// A piece of the text of the file, or of what the reader put behind it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Slice {
    pub start: u32,
    pub len: u32,
}

/// `Interface_FileParameter`.
#[derive(Clone, Copy, Debug)]
struct FileParameter {
    value: Slice,
    /// The number of a list or an entity: first as in the file, then that of its record. 0: not found.
    number: i32,
    kind: ParamType,
}

/// What stands in `idents` for a record that is no entity.
const SCOPE: i32 = -1;
const ENDSCOPE: i32 = -2;

/// The second pass of [`StepReaderData::set_entity_numbers`] looks at no more records than this. It is only needed for a
/// file that uses a number twice, and looks for each reference one record after the other.
const SCAN_LIMIT: u64 = 2_000_000_000;

pub struct StepReaderData {
    text: Vec<u8>,
    /// The first records are those of the header.
    nb_head: i32,
    nb_ents: i32,
    nb_scop: i32,
    last_sub: i32,
    idents: Vec<i32>,
    types: Vec<u32>,
    type_names: Vec<Box<str>>,
    /// Its class for each name of a type.
    classes: Vec<Option<ClassId>>,
    type_index: HashMap<Box<str>, u32>,
    /// From a part of a record of several types to the next.
    mults: HashMap<i32, i32>,
    /// Where the parameters of each record end.
    ends: Vec<u32>,
    params: Vec<FileParameter>,
    bound: Vec<Handle<Any>>,
    code_page: CodePage,
    pub(crate) check: Check,
}

/// `atoi`: digits after an optional sign, cut down to 32 bits as the C library does.
pub(crate) fn atoi(text: &[u8]) -> i32 {
    let (negative, digits) = match text.first() {
        Some(b'-') => (true, &text[1..]),
        Some(b'+') => (false, &text[1..]),
        _ => (false, text),
    };
    let mut n = 0i64;
    for d in digits.iter().take_while(|d| d.is_ascii_digit()) {
        n = n.saturating_mul(10).saturating_add(i64::from(d - b'0'));
    }
    (if negative { -n } else { n }) as i32
}

/// `Strtod`: the number at the start of the text, 0 if there is none.
pub(crate) fn strtod(text: &[u8]) -> f64 {
    let digits = |from: usize| text[from..].iter().take_while(|b| b.is_ascii_digit()).count();
    let mut end = usize::from(matches!(text.first(), Some(b'-' | b'+')));
    let mut nb = digits(end);
    end += nb;
    if text.get(end) == Some(&b'.') {
        let more = digits(end + 1);
        nb += more;
        end += 1 + more;
    }
    if nb == 0 {
        return 0.;
    }
    if matches!(text.get(end), Some(b'e' | b'E')) {
        let sign = usize::from(matches!(text.get(end + 1), Some(b'-' | b'+')));
        let more = digits((end + 1 + sign).min(text.len()));
        if more > 0 {
            end += 1 + sign + more;
        }
    }
    std::str::from_utf8(&text[..end]).ok().and_then(|t| t.parse().ok()).unwrap_or(0.)
}

impl StepReaderData {
    pub(crate) fn new(text: Vec<u8>, nb_head: i32, nb_records: usize, nb_params: usize, code_page: CodePage) -> Self {
        let mut ends = Vec::with_capacity(nb_records + 1);
        ends.push(0);
        Self {
            text,
            nb_head,
            nb_ents: 0,
            nb_scop: 0,
            last_sub: 0,
            idents: Vec::with_capacity(nb_records + 1),
            types: Vec::with_capacity(nb_records + 1),
            type_names: Vec::new(),
            classes: Vec::new(),
            type_index: HashMap::new(),
            mults: HashMap::new(),
            ends,
            params: Vec::with_capacity(nb_params),
            bound: Vec::new(),
            code_page,
            check: Check::default(),
        }
    }

    fn slice(&self, s: Slice) -> &[u8] {
        let start = s.start as usize;
        self.text.get(start..start + s.len as usize).unwrap_or(&[])
    }

    // ---- filled by the parser ----

    /// `SetRecord` for the next record.
    pub(crate) fn add_record(&mut self, ident: Slice, step_type: Slice) {
        if self.idents.is_empty() {
            // Records are counted from 1.
            self.idents.push(0);
            self.types.push(0);
        }
        let num = self.idents.len() as i32;
        let name = String::from_utf8_lossy(self.slice(step_type)).into_owned();
        if !name.starts_with('(') {
            self.nb_ents += 1;
        }
        let index = match self.type_index.get(name.as_str()) {
            Some(&i) => i,
            None => {
                let i = self.type_names.len() as u32;
                self.classes.push(ClassId::of_step_type(&name));
                self.type_names.push(name.as_str().into());
                self.type_index.insert(name.into(), i);
                i
            }
        };
        self.types.push(index);
        let further = self.slice(ident).first() == Some(&b'#');
        let ident = self.slice(ident);
        let (mut last_sub, mut nb_scop) = (self.last_sub, self.nb_scop);
        let id = match ident.first() {
            Some(b'$') => {
                // Lists are counted from 1 in their entity, from the outside to the inside, so there are not more than
                // records before this one and lists around it. Something else only comes from an error in the text.
                match atoi(&ident[1..]) {
                    sub if (1..=num.saturating_add(1000)).contains(&sub) => {
                        last_sub = last_sub.max(sub);
                        ENDSCOPE - sub
                    }
                    _ => ENDSCOPE,
                }
            }
            Some(b'#') => atoi(&ident[1..]),
            _ if ident == b"SCOPE" => {
                nb_scop += 1;
                SCOPE
            }
            // A text that begins otherwise comes from an error, too. OCCT leaves the number as it is in the memory.
            _ => ENDSCOPE,
        };
        (self.last_sub, self.nb_scop) = (last_sub, nb_scop);
        let further_part = id == 0 && further && num > self.nb_head;
        self.idents.push(id);
        if further_part {
            let prev = (self.nb_head + 1..num).rev().find(|&p| self.idents[p as usize] >= 0);
            if let Some(prev) = prev {
                self.mults.insert(prev, num);
                if self.record_type(num) < self.record_type(prev) {
                    let text = format!("Complex Type incorrect : {} / {} ... ", self.record_type(prev), self.record_type(num));
                    self.check.add_warning(text);
                }
            }
        }
    }

    /// `AddStepParam` for the record that is being filled.
    pub(crate) fn add_param(&mut self, value: Slice, kind: ParamType) {
        let number = match kind {
            ParamType::Sub | ParamType::Ident => atoi(self.slice(value).get(1..).unwrap_or(&[])),
            _ => 0,
        };
        self.params.push(FileParameter { value, number, kind });
    }

    /// `InitParams`: the record is complete.
    pub(crate) fn end_record(&mut self) {
        self.ends.push(self.params.len() as u32);
    }

    // ---- records ----

    pub fn nb_records(&self) -> i32 {
        self.ends.len() as i32 - 1
    }

    pub fn record_type(&self, num: i32) -> &str {
        self.types.get(num as usize).map_or("", |&t| &self.type_names[t as usize])
    }

    /// The number of the entity in the file. Not positive: no entity, or a further part of one.
    pub fn record_ident(&self, num: i32) -> i32 {
        self.idents.get(num as usize).copied().unwrap_or(0)
    }

    pub fn is_complex(&self, num: i32) -> bool {
        self.mults.contains_key(&num)
    }

    /// The next part of a record of several types, 0 after the last.
    pub fn next_for_complex(&self, num: i32) -> i32 {
        self.mults.get(&num).copied().unwrap_or(0)
    }

    /// The class of the entity of a record: `RecognizeByLib`, down to `CaseNum`.
    pub(crate) fn recognize(&self, num: i32) -> Option<ClassId> {
        if !self.is_complex(num) {
            return self.classes[*self.types.get(num as usize)? as usize];
        }
        let parts = std::iter::successors(Some(num), |&n| Some(self.next_for_complex(n)).filter(|&n| n != 0));
        ClassId::of_step_types(parts.map(|n| self.record_type(n)))
    }

    /// The next record of the data section that is an entity, 0 after the last.
    pub fn find_next_record(&self, num: i32) -> i32 {
        let from = if num == 0 { self.nb_head + 1 } else { num + 1 };
        (from..=self.nb_records()).find(|&n| self.idents[n as usize] > 0).unwrap_or(0)
    }

    /// The same in the header, whose entities have no numbers.
    pub fn find_next_header_record(&self, num: i32) -> i32 {
        (num + 1..=self.nb_head).find(|&n| self.idents[n as usize] >= 0).unwrap_or(0)
    }

    pub(crate) fn bind_entity(&mut self, num: i32, entity: Handle<Any>) {
        if self.bound.is_empty() {
            self.bound = vec![None; self.ends.len()];
        }
        self.bound[num as usize] = entity;
    }

    pub fn bound_entity(&self, num: i32) -> Handle<Any> {
        self.bound.get(usize::try_from(num).ok()?).copied().flatten()
    }

    // ---- parameters ----

    fn param(&self, num: i32, nump: i32) -> Option<&FileParameter> {
        let num = usize::try_from(num).ok()?;
        let (start, end) = (*self.ends.get(num.checked_sub(1)?)?, *self.ends.get(num)?);
        let at = start.checked_add(u32::try_from(nump).ok()?.checked_sub(1)?)?;
        (at < end).then(|| &self.params[at as usize])
    }

    pub fn nb_params(&self, num: i32) -> i32 {
        match usize::try_from(num) {
            Ok(n @ 1..) if n < self.ends.len() => (self.ends[n] - self.ends[n - 1]) as i32,
            _ => 0,
        }
    }

    pub fn param_type(&self, num: i32, nump: i32) -> ParamType {
        self.param(num, nump).map_or(ParamType::Void, |p| p.kind)
    }

    /// The text of a parameter in the file.
    pub fn param_value(&self, num: i32, nump: i32) -> &[u8] {
        self.param(num, nump).map_or(&[], |p| self.slice(p.value))
    }

    /// The record of a list or of an entity that a parameter refers to, 0 if there is none.
    pub fn param_number(&self, num: i32, nump: i32) -> i32 {
        self.param(num, nump).map_or(0, |p| p.number)
    }

    /// Whether a parameter is something else than `$`.
    pub fn is_param_defined(&self, num: i32, nump: i32) -> bool {
        self.param_type(num, nump) != ParamType::Void
    }

    /// How many parameters all records have together.
    pub(crate) fn total_params(&self) -> usize {
        self.params.len()
    }

    /// The record of a list, 0 if the parameter is none.
    pub fn sub_list_number(&self, num: i32, nump: i32) -> i32 {
        self.param(num, nump).filter(|p| p.kind == ParamType::Sub).map_or(0, |p| p.number)
    }

    // ---- references ----

    /// `SetEntityNumbers`: puts the number of the record in the place of each `#12` and each list.
    pub(crate) fn set_entity_numbers(&mut self) -> Result<()> {
        let nb = self.nb_records();
        let mut subs = vec![0i32; self.last_sub.max(0) as usize + 1];
        // From the number in the file to the record; -1: the number is there several times.
        let mut map: HashMap<i32, i32> = HashMap::with_capacity(self.nb_ents.max(0) as usize);
        let mut twice = false;
        for num in 1..=nb {
            let ident = self.idents[num as usize];
            if ident > 0 {
                map.entry(ident).and_modify(|n| {
                    *n = -1;
                    twice = true;
                })
                .or_insert(num);
            }
        }
        for num in 1..=nb {
            let ident = self.idents[num as usize];
            // The number of an entity with more digits than fit may look like that of a list, which there is not.
            if let Some(sub) = usize::try_from(-(i64::from(ident) + 2)).ok().and_then(|n| subs.get_mut(n)).filter(|_| ident < ENDSCOPE) {
                *sub = num;
            }
            let (start, end) = (self.ends[num as usize - 1], self.ends[num as usize]);
            for at in (start..end).rev() {
                let p = self.params[at as usize];
                match p.kind {
                    ParamType::Sub => {
                        // A list stands before the record that uses it. After an error in the text a record may seem to
                        // hold itself, where OCCT goes round in circles.
                        let n = usize::try_from(p.number).ok().and_then(|n| subs.get(n)).copied().unwrap_or(0);
                        self.params[at as usize].number = if n < num { n } else { 0 };
                    }
                    ParamType::Ident => {
                        let id = p.number;
                        self.params[at as usize].number = match map.get(&id) {
                            Some(&n) if n > 0 => n,
                            Some(_) => -id,
                            None if twice => -id,
                            None => {
                                let na = at - start + 1;
                                self.check.add_fail(format!("Unresolved Reference, Ent.Id.#{ident} Param.n0 {na} (Id.#{id})"));
                                0
                            }
                        };
                    }
                    _ => {}
                }
            }
        }
        if twice {
            self.resolve_by_scan()
        } else {
            Ok(())
        }
    }

    /// The second pass, for a file that uses a number several times: allowed if each stands in a scope of its own.
    /// References are looked for from their record on back to the start, then on to the end, past the scopes.
    fn resolve_by_scan(&mut self) -> Result<()> {
        let nb = self.nb_records();
        let nb_seq = (self.nb_ents + 2 * self.nb_scop).max(0) as usize;
        // The entities and scopes in order: their records (for the end of a scope: the place of its start, and the
        // other way round), their numbers in the file (-1: scope, -3: its end), and for each record its place.
        let mut inds = vec![0i32; nb_seq + 1];
        let mut indi = vec![0i32; nb_seq + 1];
        let mut indr = vec![0i32; nb as usize + 1];
        // The records with the exports of a scope, by the place of its start and its end.
        let mut exports: Vec<i32> = Vec::new();
        let mut map: HashMap<i32, i32> = HashMap::new();
        let mut scopes: Vec<i32> = Vec::new();
        let mut nr = 0i32;
        let mut left = SCAN_LIMIT;
        let mut step = |n: u64| {
            left = left.checked_sub(n).ok_or_else(|| StepError::Limit("too many entities with the same number".into()))?;
            Ok::<_, StepError>(())
        };
        for num in 1..=nb {
            let ident = self.idents[num as usize];
            if ident < ENDSCOPE {
                indr[num as usize] = nr + 1;
            } else if ident >= 0 {
                nr += 1;
                inds[nr as usize] = num;
                indi[nr as usize] = ident;
                indr[num as usize] = nr;
                if ident > 0 {
                    if let Some(first) = map.get_mut(&ident) {
                        // Without scopes that is wrong. With them it is if both are in the same one.
                        let mut wrong = self.nb_scop == 0;
                        if !wrong {
                            let to = first.abs();
                            let mut from = nr;
                            loop {
                                occt_parallel::tick();
                                step(1)?;
                                from -= 1;
                                if from <= to {
                                    wrong = true;
                                    break;
                                }
                                match indi[from as usize] {
                                    -1 => break,
                                    -3 => {
                                        from = inds[from as usize];
                                        if from < to {
                                            break;
                                        }
                                    }
                                    _ => {}
                                }
                            }
                        }
                        if wrong {
                            self.check.add_fail(format!("Ident defined SEVERAL TIMES : #{ident}"));
                        }
                        *first = -first.abs();
                    } else {
                        map.insert(ident, nr);
                    }
                }
            } else if ident == SCOPE {
                nr += 1;
                inds[nr as usize] = num;
                indi[nr as usize] = -1;
                scopes.push(nr);
            } else if let Some(start) = scopes.pop() {
                nr += 1;
                inds[nr as usize] = start;
                indi[nr as usize] = -3;
                inds[start as usize] = nr;
                if self.nb_params(num) > 0 {
                    if exports.is_empty() {
                        exports = vec![0; nb_seq + 1];
                    }
                    exports[nr as usize] = num;
                    exports[start as usize] = num;
                }
            }
        }
        // An entity that a scope exports counts where the scope ends.
        for nr in 0..exports.len() {
            if exports[nr] == 0 && indi[nr] != -3 {
                continue;
            }
            let num = exports[nr];
            for nump in 1..=self.nb_params(num) {
                let at = self.ends[num as usize - 1] + nump as u32 - 1;
                let p = self.params[at as usize];
                let id = -p.number;
                if p.kind != ParamType::Ident || id < 0 {
                    continue;
                }
                let mut n0 = nr as i32 - 1;
                if n0 > 0 && indi[n0 as usize] == -3 {
                    n0 -= 1;
                }
                while n0 > 0 {
                    occt_parallel::tick();
                    step(1)?;
                    match indi[n0 as usize] {
                        i if i == id => {
                            self.params[at as usize].number = inds[n0 as usize];
                            break;
                        }
                        -1 => break,
                        -3 => {
                            let found = self.find_entity_number(exports[n0 as usize], id);
                            if found > 0 {
                                self.params[at as usize].number = found;
                                break;
                            }
                            n0 = inds[n0 as usize];
                        }
                        _ => {}
                    }
                    n0 -= 1;
                }
            }
        }
        // The lists stand before the record that uses them, so they lie on a pile in the right order.
        let mut pile: Vec<i32> = Vec::new();
        for num in 1..=nb {
            let nr = indr[num as usize];
            if nr == 0 {
                continue;
            }
            for nump in (1..=self.nb_params(num)).rev() {
                let at = (self.ends[num as usize - 1] + nump as u32 - 1) as usize;
                let p = self.params[at];
                if p.kind == ParamType::Sub {
                    self.params[at].number = pile.pop().filter(|&n| n < num).unwrap_or(0);
                    continue;
                }
                let id = -p.number;
                if p.kind != ParamType::Ident || id < 0 {
                    continue;
                }
                let mut found = map.get(&id).copied().filter(|&n| n > 0).unwrap_or(0);
                if found == 0 {
                    // Back to the start.
                    let mut n0 = nr - 1;
                    if n0 > 0 && indi[n0 as usize] == -3 {
                        n0 -= 1;
                    }
                    while n0 > 0 {
                        occt_parallel::tick();
                        step(1)?;
                        let i = indi[n0 as usize];
                        if i == id {
                            found = n0;
                            break;
                        }
                        if i == -3 {
                            if let Some(&e) = exports.get(n0 as usize) {
                                found = self.find_entity_number(e, id);
                                if found > 0 {
                                    break;
                                }
                            }
                            n0 = inds[n0 as usize];
                        }
                        n0 -= 1;
                    }
                }
                if found == 0 {
                    // On to the end.
                    let mut n0 = nr + 1;
                    while n0 > 0 && n0 as usize <= nb_seq {
                        occt_parallel::tick();
                        step(1)?;
                        let i = indi[n0 as usize];
                        if i == id {
                            found = n0;
                            break;
                        }
                        if i == -1 {
                            if let Some(&e) = exports.get(n0 as usize) {
                                found = self.find_entity_number(e, id);
                                if found > 0 {
                                    break;
                                }
                            }
                            n0 = inds[n0 as usize].max(n0);
                        }
                        n0 += 1;
                    }
                }
                self.params[at].number = if found > 0 {
                    inds.get(found as usize).copied().unwrap_or(0)
                } else {
                    let nth = (1..=nr as usize).filter(|&n| indi.get(n).is_some_and(|&i| i > 0)).count();
                    step(nr as u64)?;
                    let mut ident = self.record_ident(num);
                    if ident < 0 {
                        // If no record behind it has a number, the last one it is.
                        for n in num + 1..=nb {
                            ident = self.record_ident(n);
                            if ident > 0 {
                                break;
                            }
                        }
                    }
                    let text = format!("Unresolved Reference, Ent.n0 {nth} (Id.#{ident}) Param.n0 {nump} (Id.#{id})");
                    self.check.add_fail(text);
                    0
                };
            }
            if inds.get(nr as usize) != Some(&num) {
                pile.push(num);
            }
        }
        Ok(())
    }

    /// `FindEntityNumber`: the record that a parameter of `num` with the text `#id` refers to.
    fn find_entity_number(&self, num: i32, id: i32) -> i32 {
        (1..=self.nb_params(num))
            .find(|&i| self.param_type(num, i) == ParamType::Ident && atoi(self.param_value(num, i).get(1..).unwrap_or(&[])) == id)
            .map_or(0, |i| self.param_number(num, i))
    }
}

/// What the `ReadStep` functions work with: the records, the model with the entities, and the check of the entity that is
/// being read. The `Read*` functions of `StepReaderData` are here; where they return `false` in C++, there is a fail in the
/// check, and what comes back is empty.
pub struct ReadCx<'a> {
    pub data: &'a StepReaderData,
    pub model: &'a mut StepModel,
    pub check: &'a mut Check,
}

impl ReadCx<'_> {
    fn fail(&mut self, nump: i32, name: &str, what: &str) {
        self.check.add_fail(format!("Parameter n0.{nump} ({name}){what}"));
    }

    /// The type of a parameter. `None`, with a fail, if the record has not as many.
    fn present(&mut self, num: i32, nump: i32, name: &str) -> Option<ParamType> {
        if nump > 0 && nump <= self.data.nb_params(num) {
            return Some(self.data.param_type(num, nump));
        }
        self.fail(nump, name, " absent");
        None
    }

    fn text(&self, num: i32, nump: i32) -> &str {
        std::str::from_utf8(self.data.param_value(num, nump)).unwrap_or("")
    }

    pub fn check_nb_params(&mut self, num: i32, nb: i32, name: &str) -> bool {
        if self.data.nb_params(num) == nb {
            return true;
        }
        self.check.add_fail(match name {
            "" => format!("Count of Parameters is not {nb}"),
            _ => format!("Count of Parameters is not {nb} for {name}"),
        });
        false
    }

    /// `NamedForComplex`: finds the part of a record of several types that is called `name` or `short`. Looks behind `num`
    /// first, at `num0` if that is 0, then everywhere. `true` if it was the next one.
    pub fn named_for_complex(&mut self, name: &str, short: &str, num0: i32, num: &mut i32) -> bool {
        let is = |data: &StepReaderData, n: i32| data.record_type(n) == name || (!short.is_empty() && data.record_type(n) == short);
        let next = if *num <= 0 { num0 } else { self.data.next_for_complex(*num) };
        if next != 0 && is(self.data, next) {
            *num = next;
            return true;
        }
        let mut n = num0;
        while n > 0 {
            occt_parallel::tick();
            if is(self.data, n) {
                *num = n;
                self.check.add_warning(format!("Complex Record n0.{num0}, member type {name} not in alphabetic order"));
                return false;
            }
            n = self.data.next_for_complex(n);
        }
        *num = 0;
        self.check.add_fail(format!("Complex Record n0.{num0}, member type {name} not found"));
        false
    }

    /// `ReadSubList`: the record of a list, if the parameter is one.
    pub fn read_sub_list(&mut self, num: i32, nump: i32, name: &str) -> Option<i32> {
        let sub = self.data.sub_list_number(num, nump);
        if sub > 0 {
            if self.data.nb_params(sub) == 0 {
                self.check.add_warning(format!("Parameter n0.{nump} ({name}) is an empty LIST"));
            }
            return Some(sub);
        }
        self.fail(nump, name, " not a LIST");
        None
    }

    /// A list, each item read by `item`.
    pub fn read_list<T>(&mut self, num: i32, nump: i32, name: &str, item: impl Fn(&mut Self, i32, i32) -> T) -> Vec<T> {
        let Some(sub) = self.read_sub_list(num, nump, name) else { return Vec::new() };
        (1..=self.data.nb_params(sub)).map(|i| item(self, sub, i)).collect()
    }

    /// A list whose absence is told in other words.
    pub fn read_sublist<T>(&mut self, num: i32, nump: i32, name: &str, item: impl Fn(&mut Self, i32, i32) -> T) -> Vec<T> {
        let sub = self.data.sub_list_number(num, nump);
        if sub == 0 {
            self.check.add_fail(format!("Parameter #{nump} ({name}) is not a LIST"));
            return Vec::new();
        }
        (1..=self.data.nb_params(sub)).map(|i| item(self, sub, i)).collect()
    }

    /// The points of a B-spline curve: there has to be one.
    pub fn read_points<T>(&mut self, num: i32, nump: i32, name: &str, item: impl Fn(&mut Self, i32, i32) -> T) -> Vec<T> {
        let Some(sub) = self.read_sub_list(num, nump, name) else { return Vec::new() };
        let nb = self.data.nb_params(sub);
        if nb < 1 {
            self.check.add_fail("Number of control points of the b_spline_curve_form is equal to 0");
        }
        (1..=nb).map(|i| item(self, sub, i)).collect()
    }

    /// A list of lists, called `part` in messages. The first one says how long all of them are.
    pub fn read_grid<T: Default>(&mut self, num: i32, nump: i32, name: &str, part: &str, item: impl Fn(&mut Self, i32, i32) -> T) -> Grid<T> {
        let Some(sub) = self.read_sub_list(num, nump, name) else { return Grid::default() };
        let rows = self.data.nb_params(sub);
        // Where the first item is no list, OCCT asks for record 0, which has all parameters of the file.
        let columns = match self.data.param_number(sub, 1) {
            0 => self.data.params.len() as i32,
            first => self.data.nb_params(first),
        };
        // One long row and many empty ones would make a grid that is far larger than the file.
        const SPARE: usize = 10_000;
        if columns as usize * rows as usize > self.data.params.len() + SPARE {
            self.check.add_fail(format!("Parameter n0.{nump} ({name}) : lists of different lengths"));
            return Grid::default();
        }
        let mut data = Vec::with_capacity(columns as usize * rows as usize);
        let part = format!("sub-part({part})");
        for i in 1..=rows {
            match self.read_sub_list(sub, i, &part) {
                Some(row) => data.extend((1..=columns).map(|j| item(self, row, j))),
                None => data.extend((0..columns).map(|_| T::default())),
            }
        }
        Grid::new(columns as usize, data)
    }

    /// A list of lists of any length.
    pub fn read_rows<T>(&mut self, num: i32, nump: i32, name: &str, part: &str, item: impl Fn(&mut Self, i32, i32) -> T) -> Vec<Vec<T>> {
        let Some(sub) = self.read_sub_list(num, nump, name) else { return Vec::new() };
        let part = format!("sub-part({part})");
        let mut rows = Vec::new();
        for i in 1..=self.data.nb_params(sub) {
            let row = self.read_sub_list(sub, i, &part);
            rows.push(row.map_or(Vec::new(), |row| (1..=self.data.nb_params(row)).map(|j| item(self, row, j)).collect()));
        }
        rows
    }

    pub fn read_real(&mut self, num: i32, nump: i32, name: &str) -> f64 {
        match self.present(num, nump, name) {
            Some(ParamType::Real | ParamType::Integer) => return strtod(self.data.param_value(num, nump)),
            Some(_) => self.fail(nump, name, " not a Real"),
            None => {}
        }
        0.
    }

    pub fn read_integer(&mut self, num: i32, nump: i32, name: &str) -> i32 {
        match self.present(num, nump, name) {
            Some(ParamType::Integer) => return atoi(self.data.param_value(num, nump)),
            Some(ParamType::Real) => {
                let value = strtod(self.data.param_value(num, nump)).round() as i32;
                self.fail(nump, name, " was rounded");
                return value;
            }
            Some(_) => self.fail(nump, name, " not an Integer"),
            None => {}
        }
        0
    }

    pub fn read_boolean(&mut self, num: i32, nump: i32, name: &str) -> bool {
        if nump <= 0 || nump > self.data.nb_params(num) {
            self.fail(nump, name, " absent.It was set to true");
            return true;
        }
        match (self.data.param_type(num, nump), self.data.param_value(num, nump)) {
            (ParamType::Enum, b".T.") => return true,
            (ParamType::Enum, b".F.") => return false,
            (ParamType::Enum, _) => self.fail(nump, name, " : Incorrect Boolean Value. It was set to true"),
            _ => self.fail(nump, name, " not a Boolean. It was set to true"),
        }
        true
    }

    pub fn read_logical(&mut self, num: i32, nump: i32, name: &str) -> Logical {
        match self.present(num, nump, name) {
            Some(ParamType::Enum) => match self.data.param_value(num, nump) {
                b".T." => return Logical::True,
                b".F." => return Logical::False,
                b".U." => return Logical::Unknown,
                _ => self.fail(nump, name, " : Incorrect Logical Value"),
            },
            Some(_) => self.fail(nump, name, " not a Logical"),
            None => {}
        }
        Logical::False
    }

    pub fn read_string(&mut self, num: i32, nump: i32, name: &str) -> Text {
        match self.present(num, nump, name)? {
            ParamType::Text => Some(self.clean(num, nump)),
            _ => {
                self.fail(nump, name, " not a quoted String");
                None
            }
        }
    }

    /// The warnings of `cleanText` go to the check of the file, but nobody but this function knows the string.
    fn clean(&mut self, num: i32, nump: i32) -> Box<str> {
        clean_text(self.data.param_value(num, nump), self.data.code_page, &mut self.model.global_check)
    }

    /// An enumeration. `no` is the number that the messages give the parameter; `other`: they are in other words.
    pub fn read_enum<E: EnumText>(&mut self, num: i32, nump: i32, no: i32, name: &str, other: bool) -> E {
        if self.data.param_type(num, nump) != ParamType::Enum {
            self.check.add_fail(match other {
                false => format!("Parameter #{no} ({name}) is not an enumeration"),
                true => format!("Parameter #{no} ({name}) is not enumeration"),
            });
            return E::default();
        }
        E::from_text(self.text(num, nump)).unwrap_or_else(|| {
            self.check.add_fail(match other {
                false => format!("Enumeration {} has not an allowed value", E::NAME),
                true => format!("Parameter #{no} ({name}) has not allowed value"),
            });
            E::default()
        })
    }

    /// An enumeration that may be missing, and is taken as missing if its value is wrong.
    pub fn read_optional_enum<E: EnumText>(&mut self, num: i32, nump: i32, no: i32, name: &str, other: bool) -> Option<E> {
        let fails = self.check.nb_fails();
        let value = self.read_enum(num, nump, no, name, other);
        (self.check.nb_fails() == fails).then_some(value)
    }

    /// The entity of a parameter `#12`, if its class is `class`; also if its class is not known, but then with a fail.
    fn read_reference(&mut self, num: i32, nump: i32, name: &str, class: Option<ClassId>) -> Handle<Any> {
        if self.present(num, nump, name)? != ParamType::Ident {
            self.fail(nump, name, " not an Entity");
            return None;
        }
        let nent = self.data.param_number(num, nump);
        if nent <= 0 {
            self.fail(nump, name, " : Unresolved reference");
            return None;
        }
        let entity = self.data.bound_entity(nent);
        if entity.is_some_and(|r| class.is_none_or(|c| self.model.class_of(r).is_kind(c))) {
            return entity;
        }
        self.fail(nump, name, " : Entity has illegal type");
        None
    }

    /// `ReadEntity` with the type `T`.
    pub fn read_entity<T: EntityClass>(&mut self, num: i32, nump: i32, name: &str) -> Handle<T> {
        self.read_reference(num, nump, name, Some(T::CLASS)).map(Ref::retype)
    }

    /// `ReadEntity` with the type `Standard_Transient`.
    pub fn read_any_entity(&mut self, num: i32, nump: i32, name: &str) -> Handle<Any> {
        self.read_reference(num, nump, name, None)
    }

    /// `ReadEntity` with a select type.
    pub fn read_select<S: SelectType>(&mut self, num: i32, nump: i32, name: &str) -> S {
        let Some(kind) = self.present(num, nump, name) else { return S::default() };
        match kind {
            ParamType::Ident => {
                let nent = self.data.param_number(num, nump);
                if nent <= 0 {
                    self.fail(nump, name, " : Unresolved reference");
                    return S::default();
                }
                let entity = self.data.bound_entity(nent);
                if self.model.matches::<S>(entity) {
                    return S::from_value(entity);
                }
                self.fail(nump, name, " : Entity has illegal type");
                S::from_value(entity.filter(|&r| self.model.class_of(r) == ClassId::UNDEFINED_ENTITY))
            }
            ParamType::Void => {
                self.fail(nump, name, " not an Entity");
                S::default()
            }
            _ => {
                let mut value = Value::None;
                if let Some(class) = S::MEMBER {
                    value = Value::Member(SelectMember::new(class));
                }
                let read = self.read_any(num, nump, &mut value);
                let value = match value {
                    Value::None | Value::Text => None,
                    Value::Entity(r) => Some(r),
                    Value::Member(m) => Some(self.model.make(m).any()),
                };
                // Only the last message is kept.
                if self.model.matches::<S>(value) {
                    if !read {
                        self.fail(nump, name, " : could not be read");
                    }
                    return S::from_value(value);
                }
                self.fail(nump, name, " : illegal parameter type");
                S::default()
            }
        }
    }

    /// `ReadMember` into a new `StepBasic_MeasureValueMember`.
    pub fn read_measure(&mut self, num: i32, nump: i32, name: &str) -> Handle<SelectMember> {
        let mut value = Value::Member(SelectMember::new(MemberClass::Measure));
        self.read_any(num, nump, &mut value);
        match value {
            Value::Member(m) => Some(self.model.make(m)),
            _ => {
                self.fail(nump, name, " : does not match SELECT clause");
                Some(self.model.make(SelectMember::new(MemberClass::Measure)))
            }
        }
    }

    /// `ReadMember` into a null handle: any value that is no entity and no string.
    pub(crate) fn read_member(&mut self, num: i32, nump: i32) -> Option<SelectMember> {
        let mut value = Value::None;
        match (self.read_any(num, nump, &mut value), value) {
            (true, Value::Member(m)) => Some(m),
            _ => None,
        }
    }

    /// `ReadAny`: a parameter of any kind, into the value that is there if there is one. A list with a type before it,
    /// `LENGTH_MEASURE(5.)`, gives the value its name.
    fn read_any(&mut self, num: i32, nump: i32, value: &mut Value) -> bool {
        let (mut num, mut nump) = (num, nump);
        // One round for each type round the value. The parser has a limit for how many there are.
        loop {
            occt_parallel::tick();
            let data = self.data;
            let text = data.param_value(num, nump);
            match data.param_type(num, nump) {
                ParamType::Integer | ParamType::Real => {
                    match value {
                        Value::Member(m) => m.set_real(strtod(text)),
                        _ if data.param_type(num, nump) == ParamType::Integer => {
                            let mut m = SelectMember::new(MemberClass::Int);
                            m.set_integer(atoi(text));
                            *value = Value::Member(m);
                        }
                        _ => {
                            let mut m = SelectMember::new(MemberClass::Real);
                            m.set_real(strtod(text));
                            *value = Value::Member(m);
                        }
                    }
                    return true;
                }
                ParamType::Ident => {
                    if data.param_number(num, nump) > 0 {
                        *value = data.bound_entity(data.param_number(num, nump)).map_or(Value::None, Value::Entity);
                    }
                    return !matches!(value, Value::None);
                }
                ParamType::Enum => {
                    let logical = match text {
                        b".F." => Some(Logical::False),
                        b".T." => Some(Logical::True),
                        b".U." => Some(Logical::Unknown),
                        _ => None,
                    };
                    if !matches!(value, Value::Member(_)) {
                        let class = if logical.is_some() { MemberClass::Int } else { MemberClass::Named };
                        *value = Value::Member(SelectMember::new(class));
                    }
                    if let Value::Member(m) = value {
                        match logical {
                            Some(l) => m.set_logical(l),
                            None => m.set_enum(-1, std::str::from_utf8(text).unwrap_or("")),
                        }
                    }
                    return true;
                }
                ParamType::Text => {
                    let text = self.clean(num, nump);
                    match value {
                        Value::Member(m) => m.set_string(&text),
                        _ => *value = Value::Text,
                    }
                    return true;
                }
                ParamType::Sub => {
                    let sub = data.sub_list_number(num, nump);
                    let name = data.record_type(sub);
                    if data.nb_params(sub) != 1 || name.starts_with('(') {
                        return false;
                    }
                    if let Value::Member(m) = value {
                        if m.member_class() == MemberClass::ArrReal && self.read_reals(sub, m) {
                            return true;
                        }
                    } else {
                        *value = Value::Member(SelectMember::new(MemberClass::Named));
                    }
                    if let Value::Member(m) = value {
                        if !m.set_name(name) {
                            return false;
                        }
                    }
                    (num, nump) = (sub, 1);
                }
                _ => return false,
            }
        }
    }

    /// The case `NAME((1.,2.))` of `ReadAny`.
    fn read_reals(&mut self, sub: i32, m: &mut SelectMember) -> bool {
        let data = self.data;
        let list = data.sub_list_number(sub, 1);
        if data.nb_params(list) < 2 || data.param_type(list, 1) != ParamType::Real {
            return false;
        }
        m.set_name(data.record_type(sub));
        let reals = (1..=data.nb_params(list)).filter(|&i| data.param_type(list, i) == ParamType::Real);
        m.set_reals(reals.map(|i| strtod(data.param_value(list, i))).collect());
        true
    }

    /// `ReadTypedParam`, for a value that must have a type: the record of the value, and the type.
    pub(crate) fn read_typed_param(&mut self, num: i32, nump: i32, name: &str) -> Option<(i32, String)> {
        if self.present(num, nump, name)? != ParamType::Sub {
            self.fail(nump, name, " : single, not typed");
            return None;
        }
        let sub = self.data.param_number(num, nump);
        if self.data.nb_params(sub) != 1 {
            self.fail(nump, name, " : SubList, not typed");
            return None;
        }
        Some((sub, self.data.record_type(sub).to_string()))
    }

    /// `CheckDerived`: a parameter that has to be `*`. A warning if it is not.
    pub fn check_derived(&mut self, num: i32, nump: i32, name: &str) {
        let absent = nump <= 0 || nump > self.data.nb_params(num);
        if absent || self.data.param_value(num, nump) != b"*" {
            let what = if absent { "absent" } else { "not Derived" };
            self.check.add_warning(format!("Parameter n0.{nump} ({name}) {what}"));
        }
    }

    /// Whether a kind of value was given at all.
    pub(crate) fn has_value(m: &SelectMember) -> bool {
        m.kind() != MemberKind::None
    }
}

/// What `ReadAny` works on: a handle that is null, or to an entity, a value, or a string, which nobody takes.
enum Value {
    None,
    Entity(Ref<Any>),
    Member(SelectMember),
    Text,
}
