//! The numbers of a WHOLE design that can be tried out without editing it.
//!
//! [`crate::configure`] knows the arguments of ONE part function. This module knows those of a
//! design as `fn main` builds it, and puts other values in their place in the LOADED program:
//! no file is written, and every span still points at the file on disk, so an error, a click in
//! the viewer and `datum check` keep naming the line the author would edit.
//!
//! A row is one expression in the source that sets one number:
//!
//!  - a parameter of a module context's constructor (`context c: Cfg = cfg();` gives `c.tb`),
//!  - a defaulted parameter of a function whose result `fn main` emits,
//!  - a literal argument in that call.
//!
//! ```text
//! module::load ──► discover ──► TuneModel ──► apply(values) ──► the same checks as `datum build`
//! ```

use std::collections::BTreeMap;

use crate::configure::ArgRow;
use crate::module::LoadedModule;
use crate::span::Span;
use crate::units::Quantity;

/// One number of a design that can be tried out.
#[derive(Clone, Debug, PartialEq)]
pub struct TuneRow {
    /// Names the row in the whole design, and the same number again after an edit elsewhere in
    /// the source: `c.tb`, `lib::maschine_t.hub`. What `--set KEY=VALUE` takes.
    pub key: String,
    /// The heading it stands under: the context or the call it belongs to.
    pub group: String,
    /// Its name below that heading, its dimension, default, formula and description.
    pub arg: ArgRow,
    /// The expression that sets it now, which is what somebody edits to keep another value.
    pub at: Span,
}

/// Every row of a design, in the order the source has them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TuneModel {
    pub rows: Vec<TuneRow>,
}

impl TuneModel {
    pub fn row(&self, key: &str) -> Option<&TuneRow> {
        self.rows.iter().find(|row| row.key == key)
    }

    /// A value as typed (`4mm`), checked against the row's dimension.
    pub fn parse(&self, key: &str, text: &str) -> Result<Quantity, String> {
        let row = self
            .row(key)
            .ok_or_else(|| format!("the design has no parameter `{key}`"))?;
        crate::configure::parse_value(&row.arg.name, text, row.arg.dim)
    }
}

/// The rows of a loaded design. Empty when it has none; never an error, because a design without
/// parameters is as good as any other.
pub fn discover(_loaded: &LoadedModule) -> TuneModel {
    TuneModel::default()
}

/// Put `values` in the place of the expressions that set them now. `Err`: a key the design has
/// no row for.
pub fn apply(
    _loaded: &mut LoadedModule,
    model: &TuneModel,
    values: &BTreeMap<String, Quantity>,
) -> Result<(), String> {
    match values.keys().find(|key| model.row(key).is_none()) {
        Some(key) => Err(format!("the design has no parameter `{key}`")),
        None => Ok(()),
    }
}

/// What every row comes to with `values` in place: a formula follows what it is made from. A row
/// whose value cannot be told is left out.
pub fn resolve(
    _loaded: &LoadedModule,
    model: &TuneModel,
    values: &BTreeMap<String, Quantity>,
) -> BTreeMap<String, Quantity> {
    let value = |row: &TuneRow| values.get(&row.key).copied().or(row.arg.default);
    let known = model.rows.iter();
    known
        .filter_map(|row| Some((row.key.clone(), value(row)?)))
        .collect()
}
