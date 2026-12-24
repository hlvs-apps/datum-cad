//! What holds the width of a text.
//!
//! `text_width` measures letters, which no expression gives, and a label prints rounded numbers. So a
//! small step of a parameter may leave a width as it is, and every number made from it. Here the
//! widths themselves are moved, with every parameter where it is: what moves with one depends on the
//! parameters its text was made from.

use std::collections::{BTreeMap, BTreeSet};

use super::check::{close, steps, BaseRun, StructuralReason};
use super::slots::{ir_numbers, Slot};
use super::ParametricCompile;
use crate::units::{Dimension, Quantity};

/// How many of the [`steps`] a width takes. The smaller ones drown in a number of a metre.
const TRIED: usize = 4;

/// What [`follow`] found.
#[derive(Default)]
pub(super) struct Held {
    /// The numbers of the design that move with a width, each with the parameters behind it.
    pub(super) slots: BTreeMap<Slot, BTreeSet<String>>,
    /// The parameters behind a width that could not be moved, and why not.
    pub(super) stuck: BTreeMap<String, BTreeSet<StructuralReason>>,
}

/// Move every width that depends on parameters. `drivers` are the parameters behind each text of the
/// record; a text that holds a width gets those of the width too.
pub(super) fn follow(
    base: &ParametricCompile,
    only: Option<&BTreeSet<String>>,
    run: &BaseRun,
    drivers: &mut [BTreeSet<String>],
) -> Held {
    let mut held = Held::default();
    let mut asked: BTreeMap<usize, BTreeSet<String>> = BTreeMap::new();
    // One more run for all widths with the same parameters. Parameters are only added, so this ends.
    while let Some(names) = run
        .widths()
        .find(|i| !drivers[*i].is_empty() && asked.get(i) != Some(&drivers[*i]))
        .map(|i| drivers[i].clone())
    {
        let group: Vec<usize> = run.widths().filter(|i| drivers[*i] == names).collect();
        asked.extend(group.iter().map(|i| (*i, names.clone())));
        let mut reasons = BTreeSet::new();
        let mut moved = false;
        for step in steps(Dimension::Length, Quantity::mm(0.0))
            .into_iter()
            .take(TRIED)
        {
            let widths = group.iter().map(|i| (*i, step)).collect();
            let rerun = base.at_widths(&base.set, only, &widths);
            let (design, record) = match run.taken_alike(&rerun) {
                Ok(same) => same,
                Err(why) => {
                    reasons.insert(why);
                    continue;
                }
            };
            for ((slot, a), (_, b)) in run.numbers.iter().zip(ir_numbers(design)) {
                if !close(a.value, b.value) {
                    let behind = held.slots.entry(slot.clone()).or_default();
                    behind.extend(names.iter().cloned());
                }
            }
            for text in run.moved_texts(record) {
                drivers[text].extend(names.iter().cloned());
            }
            moved = true;
            break;
        }
        if !moved {
            for name in names {
                held.stuck.entry(name).or_default().extend(&reasons);
            }
        }
    }
    held
}
