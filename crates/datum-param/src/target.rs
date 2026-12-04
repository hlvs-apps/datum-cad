//! [`ParamTarget`]: the interface every CAD writer implements.
//!
//! A writer turns a [`ParamModel`] into the target program's files. It never drops a
//! construct silently: a feature it cannot build is reported ([`EmitError::Unsupported`],
//! every one of them at once), so the caller can replace it by a
//! [`crate::model::FeatureKind::Frozen`] body and emit again. What a target builds but
//! cannot keep PARAMETRIC (a value fixed at export) it states in its
//! [`Capabilities`] and in the emitted file's header.

use std::fmt;

use crate::model::{ComponentId, Construct, ModelError, ParamModel};

/// One generated file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OutputFile {
    /// The file name, relative to the output directory.
    pub path: String,
    pub contents: String,
}

/// What part of the model to emit.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum Scope {
    /// The whole model: every component, every occurrence (the assembly).
    #[default]
    Assembly,
    /// One component alone, built at the document's origin in its own frame (a single
    /// part of an assembly).
    Component(ComponentId),
}

/// How to emit.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EmitOptions {
    /// The output files' stem (`<stem>.ts`, …).
    pub stem: String,
    /// The whole assembly or a single part.
    pub scope: Scope,
    /// Whether the script measures what it built and reports it (bodies, volumes,
    /// parameter values) — the acceptance-check output.
    pub report: bool,
    /// The free parameters come from a shared PARAMETERS document (its identity): the
    /// script derives them from it instead of setting their values (one parameter for
    /// several part documents, docs/targets/FUSION.md §13.6). `None`: its own values.
    pub parameters: Option<String>,
}

impl Default for EmitOptions {
    fn default() -> Self {
        EmitOptions {
            stem: "model".to_string(),
            scope: Scope::Assembly,
            report: true,
            parameters: None,
        }
    }
}

/// How well a target builds one construct.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Support {
    /// Built, and follows every parameter change.
    Parametric,
    /// Built; the note says what is fixed at export (or which cases are reported
    /// unsupported).
    Partial(&'static str),
    /// Not built: always reported, never dropped.
    Unsupported(&'static str),
}

/// One row of a target's capability table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Capability {
    pub construct: Construct,
    pub support: Support,
    /// Whether the recipe was run and measured in the real target program.
    pub proven: bool,
}

/// A target's capability table: one row per [`Construct`], in [`Construct::ALL`] order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Capabilities {
    pub target: &'static str,
    pub rows: Vec<Capability>,
}

impl Capabilities {
    /// The row of `construct`, if the table has one.
    pub fn row(&self, construct: Construct) -> Option<&Capability> {
        self.rows.iter().find(|r| r.construct == construct)
    }
}

/// One construct of the model a target cannot build.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Unsupported {
    /// `component/feature`, `occurrence <name>`, `parameter <name>`, …
    pub site: String,
    pub construct: Construct,
    pub reason: String,
}

/// Why an emit produced no files.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EmitError {
    /// The model breaks a rule ([`ParamModel::validate`]).
    Invalid(Vec<ModelError>),
    /// Constructs the target cannot build — every one of them.
    Unsupported(Vec<Unsupported>),
    /// The options name something the model does not have.
    Options(String),
}

impl fmt::Display for EmitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            EmitError::Invalid(errs) => {
                let l: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
                write!(f, "invalid model: {}", l.join("; "))
            }
            EmitError::Unsupported(u) => {
                let l: Vec<String> = u
                    .iter()
                    .map(|u| format!("{} ({}): {}", u.site, u.construct.name(), u.reason))
                    .collect();
                write!(f, "unsupported: {}", l.join("; "))
            }
            EmitError::Options(m) => f.write_str(m),
        }
    }
}

/// A CAD target writer.
pub trait ParamTarget {
    /// The target's name (`fusion`, …).
    fn name(&self) -> &'static str;
    /// What it can build, per construct.
    fn capabilities(&self) -> Capabilities;
    /// The files for `model`. Deterministic: the same model and options give the same
    /// bytes.
    fn emit(&self, model: &ParamModel, options: &EmitOptions)
        -> Result<Vec<OutputFile>, EmitError>;
}
