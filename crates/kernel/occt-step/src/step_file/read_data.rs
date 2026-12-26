// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepFile_ReadData`: collects the records while the parser finds them.
//!
//! The pages of memory of the C++ are lists here, and its pointers are places in them.

use crate::error::{Result, StepError};
use crate::step_data::{CodePage, ParamType, Slice, StepReaderData};

/// No record, no argument.
const NONE: u32 = u32::MAX;

/// How deep lists may lie in each other. Real files stay below ten.
const MAX_DEPTH: usize = 200;

/// Texts that are not in the file. They stand behind it.
struct Fixed {
    sub_list: Slice,
    scope: Slice,
    nil: Slice,
    id_zero: Slice,
}

struct Argument {
    next: u32,
    value: Slice,
    kind: ParamType,
}

struct Record {
    /// While it is being read: the record it stands in. Then: the one after it.
    next: u32,
    first: u32,
    last: u32,
    ident: Slice,
    step_type: Slice,
}

pub(super) struct ReadData<'a> {
    file: &'a [u8],
    /// The texts that the reader makes. Their places count on from the end of the file.
    made: Vec<u8>,
    has_nul: bool,
    fixed: Fixed,
    /// `$1`, `$2`, ...
    subs: Vec<Slice>,
    records: Vec<Record>,
    arguments: Vec<Argument>,
    nb_rec: usize,
    nb_head: usize,
    /// An ident was read, and its record waits for a type.
    has_record: bool,
    num_sub: usize,
    error_arg: bool,
    result: Slice,
    curr_type: Slice,
    sub_arg: Slice,
    type_arg: ParamType,
    first_rec: u32,
    curr_rec: u32,
    last_rec: u32,
    /// The records that a scope interrupts.
    scopes: Vec<u32>,
    pub errors: Vec<String>,
    /// Why reading cannot go on.
    pub stop: Option<StepError>,
}

fn is_none(i: u32) -> bool {
    i == NONE
}

impl<'a> ReadData<'a> {
    pub fn new(file: &'a [u8]) -> Result<Self> {
        // Places are kept in 32 bits, and there has to be room for what comes behind the file.
        const LONGEST: usize = u32::MAX as usize / 2;
        let file_len = file.len();
        if file_len > LONGEST {
            return Err(StepError::Limit(format!("the file is longer than {LONGEST} bytes")));
        }
        let has_nul = file.contains(&0);
        let mut made = Vec::new();
        let mut put = |s: &str| {
            let start = (file_len + made.len()) as u32;
            made.extend_from_slice(s.as_bytes());
            Slice { start, len: s.len() as u32 }
        };
        let fixed = Fixed { sub_list: put("/* (SUB) */"), scope: put("SCOPE"), nil: put(" "), id_zero: put("#0") };
        Ok(Self {
            curr_type: fixed.sub_list,
            file,
            made,
            has_nul,
            fixed,
            subs: Vec::new(),
            records: Vec::new(),
            arguments: Vec::new(),
            nb_rec: 0,
            nb_head: 0,
            has_record: false,
            num_sub: 0,
            error_arg: false,
            result: Slice::default(),
            sub_arg: Slice::default(),
            type_arg: ParamType::Sub,
            first_rec: NONE,
            curr_rec: NONE,
            last_rec: NONE,
            scopes: Vec::new(),
            errors: Vec::new(),
            stop: None,
        })
    }

    fn slice(&self, s: Slice) -> &[u8] {
        let (start, len) = (s.start as usize, s.len as usize);
        let (text, start) = start.checked_sub(self.file.len()).map_or((self.file, start), |at| (&self.made[..], at));
        text.get(start..start + len).unwrap_or(&[])
    }

    /// Puts a text behind the others.
    fn make(&mut self, text: &[u8]) -> Slice {
        let start = (self.file.len() + self.made.len()) as u32;
        self.made.extend_from_slice(text);
        Slice { start, len: text.len() as u32 }
    }

    // ---- called by the scanner ----

    /// `CreateNewText`: the word that was just read. While an argument is wrong its words are put together.
    pub fn create_new_text(&mut self, start: usize, len: usize) {
        let mut new = Slice { start: start as u32, len: len as u32 };
        if self.has_nul {
            // A string of C ends at the first 0.
            let end = self.slice(new).iter().position(|&b| b == 0);
            new.len = end.map_or(new.len, |e| e as u32);
        }
        // This word is never put together with others.
        if self.error_arg && self.slice(new) != b"CARTESIAN_POINT" {
            let both = [self.slice(self.result), self.slice(new)].concat();
            // A wrong argument that goes on and on would be copied again with each word.
            if self.made.len() + both.len() > self.file.len().max(1 << 20).min(u32::MAX as usize / 8) * 4 {
                self.stop.get_or_insert(StepError::Limit("a parameter goes on without end".into()));
                return;
            }
            new = self.make(&both);
        }
        self.result = new;
    }

    pub fn set_type_arg(&mut self, kind: ParamType) {
        self.type_arg = kind;
    }

    pub fn prepare_new_arg(&mut self) {
        self.error_arg = false;
    }

    // ---- called by the parser ----

    fn create_new_record(&mut self, ident: Slice, step_type: Slice) -> u32 {
        self.records.push(Record { next: NONE, first: NONE, last: NONE, ident, step_type });
        self.records.len() as u32 - 1
    }

    fn add_new_record(&mut self, record: u32) {
        self.nb_rec += 1;
        if is_none(self.first_rec) {
            self.first_rec = record;
        }
        if let Some(last) = self.records.get_mut(self.last_rec as usize) {
            last.next = record;
        }
        self.last_rec = record;
    }

    /// A closing parenthesis: the record is complete, and the one around it goes on.
    pub fn record_new_entity(&mut self) {
        self.error_arg = false;
        let record = self.curr_rec;
        let Some(r) = self.records.get_mut(record as usize) else { return };
        let (ident, around) = (r.ident, r.next);
        r.next = NONE;
        self.add_new_record(record);
        self.set_type_arg(ParamType::Sub);
        self.sub_arg = ident;
        self.curr_rec = around;
    }

    pub fn record_ident(&mut self) {
        self.curr_rec = self.create_new_record(self.result, Slice::default());
        self.has_record = true;
    }

    /// The type before a list, `LENGTH_MEASURE(`.
    pub fn record_type_text(&mut self) {
        self.curr_type = self.result;
    }

    pub fn record_type(&mut self) {
        if !self.has_record {
            self.curr_rec = self.create_new_record(self.fixed.id_zero, Slice::default());
        }
        let result = self.result;
        if let Some(r) = self.records.get_mut(self.curr_rec as usize) {
            r.step_type = result;
        }
        self.has_record = false;
        self.num_sub = 0;
    }

    /// An opening parenthesis. Inside of a record it begins a list, which is a record, too.
    pub fn record_list_start(&mut self) {
        if self.num_sub > 0 {
            if self.num_sub > MAX_SUBS || self.depth() > MAX_DEPTH {
                self.stop.get_or_insert(StepError::Limit(format!("lists lie more than {MAX_DEPTH} deep in each other")));
                return;
            }
            while self.subs.len() < self.num_sub {
                occt_parallel::tick();
                let sub = self.make(format!("${}", self.subs.len() + 1).as_bytes());
                self.subs.push(sub);
            }
            let mut ident = self.subs[self.num_sub - 1];
            if self.error_arg && self.num_sub > 2 {
                // `RecordNewText` puts the number behind the text of the wrong argument, too.
                let both = [self.slice(self.result), self.slice(ident)].concat();
                ident = self.make(&both);
            }
            let around = self.curr_rec;
            let sub = self.create_new_record(ident, self.curr_type);
            self.curr_type = self.fixed.sub_list;
            self.records[sub as usize].next = around;
            self.curr_rec = sub;
        }
        self.error_arg = false;
        self.num_sub += 1;
    }

    /// How many records are open. Never more than [`MAX_DEPTH`], so this is short.
    fn depth(&self) -> usize {
        let around = |&r: &u32| self.records.get(r as usize).map(|r| r.next).filter(|&r| !is_none(r));
        std::iter::successors(Some(self.curr_rec), around).take(MAX_DEPTH + 2).count()
    }

    pub fn create_new_arg(&mut self) {
        let kind = self.type_arg;
        let value = if kind == ParamType::Sub { self.sub_arg } else { self.result };
        if kind == ParamType::Misc {
            self.error_arg = true;
        }
        let new = self.arguments.len() as u32;
        let Some(r) = self.records.get_mut(self.curr_rec as usize) else { return };
        if is_none(r.first) {
            r.first = new;
        } else if let Some(last) = self.arguments.get_mut(r.last as usize) {
            last.next = new;
        }
        r.last = new;
        self.arguments.push(Argument { next: NONE, value, kind });
    }

    /// A parameter that is none. Several wrong words after another make one argument.
    pub fn create_error_arg(&mut self) {
        if !self.error_arg {
            self.set_type_arg(ParamType::Misc);
            self.create_new_arg();
            self.error_arg = true;
            return;
        }
        let result = self.result;
        let last = self.records.get(self.curr_rec as usize).map(|r| r.last);
        if let Some(a) = last.and_then(|l| self.arguments.get_mut(l as usize)) {
            a.value = result;
        }
    }

    pub fn add_new_scope(&mut self) {
        self.scopes.push(self.curr_rec);
        let r = self.create_new_record(self.fixed.scope, self.fixed.nil);
        self.add_new_record(r);
    }

    pub fn final_of_scope(&mut self) {
        let Some(interrupted) = self.scopes.pop() else { return };
        // `SCOPE` for the end, too, as in the C++.
        let r = self.create_new_record(self.fixed.scope, self.fixed.nil);
        if self.slice(self.sub_arg).first() == Some(&b'$') {
            self.curr_rec = r;
            self.type_arg = ParamType::Sub;
            self.create_new_arg();
        }
        self.add_new_record(r);
        self.curr_rec = interrupted;
        self.has_record = true;
    }

    pub fn final_of_head(&mut self) {
        self.nb_head = self.nb_rec;
    }

    // ---- the result ----

    /// What was read, apart from the text of the file.
    pub fn finish(self) -> Records {
        let Self { made, records, arguments, nb_rec, nb_head, first_rec, errors, .. } = self;
        Records { made, records, arguments, nb_rec, nb_head, first_rec, errors }
    }
}

/// The records of a file whose text is somewhere else.
pub(super) struct Records {
    made: Vec<u8>,
    records: Vec<Record>,
    arguments: Vec<Argument>,
    nb_rec: usize,
    nb_head: usize,
    first_rec: u32,
    errors: Vec<String>,
}

impl Records {
    /// The records in order, with the messages of the parser in their check.
    pub fn into_reader_data(self, mut file: Vec<u8>, code_page: CodePage) -> StepReaderData {
        file.extend_from_slice(&self.made);
        let mut data = StepReaderData::new(file, self.nb_head as i32, self.nb_rec, self.arguments.len(), code_page);
        let mut at = self.first_rec;
        while let Some(r) = self.records.get(at as usize) {
            occt_parallel::tick();
            data.add_record(r.ident, r.step_type);
            let mut a = r.first;
            while let Some(arg) = self.arguments.get(a as usize) {
                occt_parallel::tick();
                data.add_param(arg.value, arg.kind);
                a = arg.next;
            }
            data.end_record();
            at = r.next;
        }
        data.check.fails.extend(self.errors);
        data
    }
}

/// How many lists one record may have.
const MAX_SUBS: usize = 100_000_000;
