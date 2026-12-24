//! The texts some calls of a function pass, by value: a text is no parameter anybody can set, so
//! calls that differ in one are different parts.

use std::collections::BTreeMap;

use super::{Evaluator, Value, DEFAULT_FUEL};
use crate::ast::Program;
use crate::span::Span;

/// The texts one call passes, by parameter (`name`, or `c.name` of a struct).
pub(crate) type CallTexts = BTreeMap<String, String>;

/// The texts the calls of `symbol` at `calls` pass when `fn main` runs. `None`: it did not run.
pub(crate) fn texts_at_calls(
    program: &Program,
    symbol: &str,
    calls: &[Span],
) -> Vec<Option<CallTexts>> {
    let key = |at: &Span| (*at, symbol.to_string());
    let mut ev = Evaluator::new(program, DEFAULT_FUEL);
    ev.watched_calls = calls.iter().map(|at| (key(at), None)).collect();
    ev.run();
    let mut texts = std::mem::take(&mut ev.watched_texts);
    calls.iter().map(|at| texts.remove(&key(at))).collect()
}

impl Evaluator<'_> {
    /// Note the texts in the `value` the watched `call` binds its parameter `name` to.
    pub(super) fn note_texts(&mut self, call: &(Span, String), name: &str, value: &Value) {
        let seen = self.watched_texts.entry(call.clone()).or_default();
        match value {
            Value::Text(text) => {
                seen.insert(name.to_string(), text.content().to_string());
            }
            Value::Signature(_, fields) => {
                for (field, value) in fields {
                    if let Value::Text(text) = value {
                        seen.insert(format!("{name}.{field}"), text.content().to_string());
                    }
                }
            }
            _ => {}
        }
    }
}
