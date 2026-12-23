//! The words for what goes in along a path: a carriage, or its track over it, alone or with what is
//! on it.

use super::super::{and_list, fmt, range_words};
use super::Writer;
use crate::insertion::threading::Threading;
use crate::ir::ConnectorKind;

impl Writer<'_> {
    /// The line of `members` threaded in as one (`th`, its arc lengths the carriage's in the
    /// track): the first one is the carriage run along its path from an open end, or the track over
    /// it.
    pub(super) fn threading_line(&self, th: &Threading, members: &[usize]) -> Option<String> {
        let e = self
            .graph
            .edges
            .iter()
            .find(|e| e.connector == th.connector)?;
        let ConnectorKind::PathRail { joint } = self.kind(th.connector)? else {
            return None;
        };
        let (track, carriage) = (self.name(e.a), self.name(e.b));
        let end = if th.entry <= 0.0 { "start" } else { "end" };
        let (entry, seat) = (fmt(th.entry), fmt(th.seat));
        let range = range_words(self.design, joint);
        let travels = range.trim_start_matches("it ");
        let names: Vec<String> = members
            .iter()
            .map(|&m| format!("`{}`", self.name(m)))
            .collect();
        let (what, it) = match names.as_slice() {
            [one] => (one.clone(), "it".to_string()),
            _ => (
                format!("{} as one unit", and_list(&names)),
                format!("`{carriage}`"),
            ),
        };
        let mut line = if members.first() == Some(&e.a) {
            format!(
                "Thread {what} over `{carriage}` as its track (`{carriage}` {travels}), the {end} of \
                 its path (s = {entry}mm) first, until `{carriage}` is at its seat at s = {seat}mm."
            )
        } else {
            format!(
                "Thread {what} onto its guide on `{track}` ({it} {travels}), in at the {end} of its \
                 path (s = {entry}mm) and along the path to its seat at s = {seat}mm."
            )
        };
        // What only lies, turns or slides on the others stays where it is by hand, a bought part too,
        // and also where a part or a bolt that goes in later fastens it.
        let here = |k: usize| members.contains(&k) || th.with.contains(&k);
        let later = |c: usize| {
            let mut hardware = self.order.hardware.iter();
            hardware.any(|h| h.connector == c && !h.bench)
        };
        let fixed = crate::retention::rigid_clusters_where(self.design, self.graph, |e| {
            here(e.a) && here(e.b) && !later(e.connector)
        });
        let bought = th.along.iter().filter(|&k| th.with.contains(k));
        let loose: Vec<String> = members
            .iter()
            .chain(bought)
            .filter(|&&m| fixed.get(m) != members.first().and_then(|&b| fixed.get(b)))
            .map(|&m| format!("`{}`", self.name(m)))
            .collect();
        if !loose.is_empty() {
            line.push_str(&format!(
                " Keep {} in place on the way: nothing fastens {} to the others.",
                and_list(&loose),
                if loose.len() == 1 { "it" } else { "them" }
            ));
        }
        Some(line)
    }

    /// How a bought part is named on the bench of `members`, which `m` begins: one that hangs on
    /// another part belongs there. One outside the unit is named only where it is in by then.
    pub(super) fn bought_on(&self, k: usize, m: usize, members: &[usize]) -> String {
        let env = |k: usize| {
            let part = self.graph.parts.get(k);
            part.is_some_and(|p| self.design.is_environment(p.shape))
        };
        let holds = crate::insertion::threading::holders(self.design, self.graph, &env, k);
        let is_in = |p: &usize| self.place(*p) < self.place(m) && self.place(*p).is_some();
        let mut all = members
            .iter()
            .copied()
            .chain((0..holds.len()).filter(is_in));
        match all.find(|&p| holds[p]) {
            Some(p) if p != m => format!("`{}` (on `{}`)", self.name(k), self.name(p)),
            _ => format!("`{}`", self.name(k)),
        }
    }
}

/// The sentence that says which environment geometry was in on a threading: it follows the step, or
/// the line that begins the unit that is threaded (its parts may go onto a bought one). `shown`:
/// how such a part is named there.
pub(super) fn put_on_first(th: Option<&Threading>, shown: &dyn Fn(usize) -> String) -> String {
    let with = th.into_iter().flat_map(|th| &th.with);
    let with: Vec<String> = with.map(|&k| shown(k)).collect();
    let (it, goes) = match with.len() {
        0 => return String::new(),
        1 => ("it", "it goes"),
        _ => ("them", "they go"),
    };
    format!(
        " The way in was checked with {} in place: put {it} there first (whether {goes} in \
         afterwards is not checked).",
        and_list(&with)
    )
}
