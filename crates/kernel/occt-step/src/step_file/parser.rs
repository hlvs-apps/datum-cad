// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `step.yacc`, as bison 3 made `step.tab.cxx` of it: finds the records in the words, and goes on after an error.
//!
//! The tables are those of bison, so that every wrong file is read as far, and with the same messages, as in OCCT. The
//! grammar, with the numbers of its rules:
//!
//! ```text
//! 6  stepf1  : STEP HEADER headl ENDSEC endhead model ENDSEC finstep
//! 7  stepf2  : STEP HEADER ENDSEC endhead model ENDSEC ENDSTEP
//! 8  stepf3  : STEP HEADER ENDSEC endhead model error
//! 14 headent : enttype listarg ';'      15 | error
//! 16 endhead : DATA
//! 17 unarg   : IDENT   18 | QUID   19 | listarg   20 | listype listarg   21 | error
//! 25 listarg : deblist finlist   26 | deblist arglist finlist
//! 31 bloc    : entlab '=' unent ';'   32 | entlab '=' debscop model finscop unent ';'
//! 33         | entlab '=' debscop finscop unent ';'   34 | error
//! 37 unent   : enttype listarg   38 | '(' plex ')'
//! 44 finscop : ENDSCOPE   45 | ENDSCOPE debexp export '/'
//! ```

use super::read_data::ReadData;
use super::scanner::{Scanner, Token};
use crate::error::StepError;
use crate::step_data::ParamType;

const FINAL_STATE: usize = 7;
const PACT_NINF: i32 = -24;
const TABLE_NINF: i32 = -9;
/// The number of kinds of words. The kinds of the left sides of the rules come after them.
const NTOKENS: usize = 27;
const ERROR: i32 = 1;
const EOF: i32 = 0;

/// `yypact_`: where in the table the actions of a state begin
static PACT: [i8; 83] = [
    26, 5, -24, -24, -24, 35, 29, -24, -24, 41, -24, 43, -24, 36, -24, 45, 41, -24, -24, 3, 38, -24, -24, 40,
    -24, 32, 45, -24, -24, -24, -24, -24, -24, 36, -24, -24, 9, -24, 60, 56, -24, -3, 51, -24, 17, -24, -24, -24,
    53, 44, 6, 36, 59, -24, 0, 36, -24, 42, 6, 2, -24, 47, -24, -24, 36, -24, -24, 55, 2, 49, -24, 52,
    -24, -24, -24, -14, 50, -24, -24, 55, -24, -24, -24,
];
/// `yydefact_`: the rule by which a state reduces if the table says nothing
static DEFACT: [i8; 83] = [
    0, 0, 9, 10, 11, 0, 0, 1, 15, 0, 47, 0, 12, 0, 16, 0, 0, 13, 23, 0, 0, 34, 46, 0,
    29, 0, 0, 21, 22, 17, 18, 24, 27, 0, 25, 19, 0, 14, 34, 0, 30, 0, 0, 20, 0, 26, 7, 39,
    0, 0, 0, 0, 0, 28, 0, 0, 31, 44, 0, 0, 37, 4, 6, 38, 0, 35, 43, 0, 0, 0, 2, 5,
    36, 40, 41, 0, 0, 33, 3, 0, 45, 32, 42,
];
/// `yypgoto_`: where in the table the states after a left side begin
static PGOTO: [i8; 27] = [
    -24, -24, -24, -24, -24, -24, -24, -24, 62, 58, 31, -24, -24, 46, -13, -24, -23, -21, -24, -6, -24, -2, -24, -24,
    18, -24, -5,
];
/// `yydefgoto_`: the state after a left side if the table says nothing
static DEFGOTO: [i8; 27] = [
    -1, 71, 62, 2, 3, 4, 5, 11, 12, 15, 32, 33, 19, 34, 35, 36, 23, 24, 54, 49, 50, 74, 75, 67,
    59, 25, 51,
];
/// `yytable_`: the next state, or minus the rule to reduce by
static TABLE: [i8; 83] = [
    20, 13, 40, 42, 27, 47, 13, 21, 10, 6, 79, 10, 80, 10, 28, 57, 22, 29, 27, 48, 43, 40, 30, 63,
    48, 18, 31, 58, 28, 1, 8, 29, 31, 44, 9, 7, 30, 40, 60, 18, 10, 38, 65, 55, 8, 39, 21, 14,
    16, 64, 22, 72, 21, 69, 10, 22, 52, 41, 18, 37, -8, 22, 76, 46, 10, 56, 61, 70, 66, 73, 77, 81,
    78, 17, 26, 53, 68, 82, 0, 0, 0, 0, 45,
];
/// `yycheck_`: for which word or state an entry of the table is
static CHECK: [i8; 83] = [
    13, 6, 23, 26, 1, 8, 11, 1, 11, 4, 24, 11, 26, 11, 11, 9, 10, 14, 1, 22, 33, 42, 19, 23,
    22, 22, 23, 50, 11, 3, 1, 14, 23, 24, 5, 0, 19, 58, 51, 22, 11, 1, 55, 48, 1, 5, 1, 6,
    5, 54, 10, 64, 1, 59, 11, 10, 5, 25, 22, 21, 0, 10, 68, 7, 11, 21, 7, 20, 26, 14, 21, 21,
    20, 11, 16, 44, 58, 79, -1, -1, -1, -1, 36,
];
/// `yyr1_`: the left side of a rule
static R1: [u8; 48] = [
    0, 27, 28, 28, 29, 29, 30, 31, 32, 33, 33, 33, 34, 34, 35, 35, 36, 37, 37, 37, 37, 37, 38, 39,
    40, 41, 41, 42, 42, 43, 43, 44, 44, 44, 44, 45, 45, 46, 46, 47, 48, 49, 49, 50, 51, 51, 52, 53,
];
/// `yyr2_`: the length of its right side
static R2: [u8; 48] = [
    0, 2, 1, 2, 1, 2, 8, 7, 6, 1, 1, 1, 1, 2, 3, 1, 1, 1, 1, 1, 2, 1, 1, 1,
    1, 2, 3, 1, 3, 1, 2, 4, 7, 6, 1, 2, 3, 2, 3, 1, 1, 1, 3, 1, 1, 4, 1, 1,
];
/// `yytname_`: the words in the messages.
static NAMES: [&str; 27] = [
    "end of file", "error", "invalid token", "STEP", "HEADER", "ENDSEC", "DATA",
    "ENDSTEP", "SCOPE", "ENDSCOPE", "ENTITY", "TYPE", "INTEGER", "FLOAT",
    "IDENT", "TEXT", "NONDEF", "ENUM", "HEXA", "QUID", "' '",
    "';'", "'('", "')'", "','", "'='", "'/'",
];

fn at(table: &[i8], i: i32) -> Option<i32> {
    table.get(usize::try_from(i).ok()?).map(|&v| i32::from(v))
}

/// `yy_lr_goto_state_`: the state after `left` was found in `state`.
fn goto(state: usize, left: usize) -> usize {
    let i = i32::from(PGOTO[left - NTOKENS]) + state as i32;
    if at(&CHECK, i) == Some(state as i32) {
        at(&TABLE, i).unwrap_or(0) as usize
    } else {
        DEFGOTO[left - NTOKENS] as usize
    }
}

/// `yysyntax_error_`: what was found, and what could stand there if that is not too much.
fn syntax_error(state: usize, token: Option<Token>) -> String {
    let Some(token) = token else { return "syntax error".into() };
    let mut text = format!("syntax error, unexpected {}", NAMES[token as usize]);
    let pact = i32::from(PACT[state]);
    if pact == PACT_NINF {
        return text;
    }
    let expected: Vec<&str> = (0..NTOKENS as i32)
        .filter(|&x| x != ERROR && at(&CHECK, x + pact) == Some(x) && at(&TABLE, x + pact) != Some(TABLE_NINF))
        .map(|x| NAMES[x as usize])
        .collect();
    if (1..=4).contains(&expected.len()) {
        text += ", expecting ";
        text += &expected.join(" or ");
    }
    text
}

/// `parser::error`: notes the message with the line in which it happened.
fn error(message: &str, scanner: &Scanner, data: &mut ReadData) {
    let what = message.strip_prefix("syntax error, ").unwrap_or("");
    let mut text = format!("Undefined Parsing: Line {}: Incorrect syntax", scanner.lineno() + 1);
    if !what.is_empty() {
        text += ": ";
        text += what;
    }
    // The C++ puts it into 120 characters, the last of them for the end of the string.
    text.truncate(119);
    data.errors.push(text);
}

/// The actions of the rules.
fn reduce(rule: usize, data: &mut ReadData, errors: &mut u8) {
    match rule {
        16 => data.final_of_head(),
        17 | 40 => {
            data.set_type_arg(ParamType::Ident);
            data.create_new_arg();
        }
        18..=20 => data.create_new_arg(),
        21 => data.create_error_arg(),
        22 => data.record_type_text(),
        23 | 43 => data.record_list_start(),
        24 => {
            data.record_new_entity();
            *errors = 0;
        }
        39 => data.add_new_scope(),
        44 => data.final_of_scope(),
        45 => {
            data.record_new_entity();
            data.final_of_scope();
        }
        46 => data.record_ident(),
        47 => data.record_type(),
        _ => {}
    }
}

/// `parser::parse`. A file with errors in it is read as far as it goes; `Err` if nothing can be done with it.
pub(super) fn parse(scanner: &mut Scanner, data: &mut ReadData) -> Result<(), StepError> {
    let mut stack: Vec<usize> = vec![0];
    // Words still to come before the next error is told.
    let mut errors = 0u8;
    let mut next: Option<Token> = None;
    while let Some(&state) = stack.last() {
        if let Some(stop) = data.stop.take() {
            return Err(stop);
        }
        if state == FINAL_STATE {
            return Ok(());
        }
        let pact = i32::from(PACT[state]);
        let mut action = 0;
        if pact != PACT_NINF {
            let token = *next.get_or_insert_with(|| scanner.lex(data));
            let i = pact + token as i32;
            if at(&CHECK, i) == Some(token as i32) {
                action = at(&TABLE, i).unwrap_or(0);
                if action > 0 {
                    errors = errors.saturating_sub(1);
                    stack.push(action as usize);
                    next = None;
                    continue;
                }
                if action == TABLE_NINF {
                    action = 0;
                }
            } else {
                action = -i32::from(DEFACT[state]);
            }
        } else {
            action = -i32::from(DEFACT[state]);
        }
        if action < 0 {
            let rule = -action as usize;
            reduce(rule, data, &mut errors);
            if rule == 11 {
                return Ok(());
            }
            let below = stack.len().saturating_sub(R2[rule].into()).max(1);
            stack.truncate(below);
            let from = stack.last().copied().unwrap_or(0);
            stack.push(goto(from, R1[rule].into()));
            continue;
        }
        // Neither: an error.
        if errors == 0 {
            error(&syntax_error(state, next), scanner, data);
        }
        if errors == 3 {
            match next {
                Some(t) if t as i32 == EOF => return Err(gives_up(data)),
                _ => next = None,
            }
        }
        // Back to a state that goes on after an error.
        errors = 3;
        loop {
            let Some(&state) = stack.last() else { return Err(gives_up(data)) };
            let i = i32::from(PACT[state]) + ERROR;
            let found = at(&CHECK, i) == Some(ERROR) && i32::from(PACT[state]) != PACT_NINF;
            if let Some(to) = at(&TABLE, i).filter(|&to| found && to > 0) {
                stack.push(to as usize);
                break;
            }
            if stack.len() == 1 {
                return Err(gives_up(data));
            }
            stack.pop();
        }
    }
    Err(gives_up(data))
}

fn gives_up(data: &ReadData) -> StepError {
    StepError::Syntax(data.errors.last().cloned().unwrap_or_default())
}
