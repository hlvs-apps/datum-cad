// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Interface_Check` and `Interface_ReportEntity`: what is wrong with an entity.

use crate::entities::{Any, Handle, Ref};

/// `Interface_Check`: messages about one entity or the whole model. A fail makes the entity unusable, a warning does not.
///
/// The C++ keeps each message twice, with and without its numbers filled in; only the finished text is kept here.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Check {
    pub entity: Handle<Any>,
    pub fails: Vec<String>,
    pub warnings: Vec<String>,
}

impl Check {
    pub fn new(entity: Handle<Any>) -> Self {
        Self { entity, ..Self::default() }
    }

    pub fn add_fail(&mut self, text: impl Into<String>) {
        self.fails.push(text.into());
    }

    pub fn add_warning(&mut self, text: impl Into<String>) {
        self.warnings.push(text.into());
    }

    pub fn has_failed(&self) -> bool {
        !self.fails.is_empty()
    }

    pub fn nb_fails(&self) -> usize {
        self.fails.len()
    }

    pub fn clear_fails(&mut self) {
        self.fails.clear();
    }

    pub fn is_empty(&self) -> bool {
        self.fails.is_empty() && self.warnings.is_empty()
    }

    /// `Mend(pref)`: puts `text` before every fail. The last one is taken and put back first, so their order turns.
    pub fn mend(&mut self, text: &str) {
        self.fails.reverse();
        for f in &mut self.fails {
            *f = format!("{text} : {f}");
        }
    }

    pub fn get_messages(&mut self, other: &Self) {
        self.fails.extend_from_slice(&other.fails);
        self.warnings.extend_from_slice(&other.warnings);
    }
}

/// `Interface_ReportEntity`: the check of an entity that could not be read as it should, and what stands for it.
#[derive(Clone, Debug, PartialEq)]
pub struct ReportEntity {
    pub check: Check,
    pub concerned: Ref<Any>,
    /// The record as it stands in the file, where the entity could not be made of it.
    pub content: Handle<Any>,
}
