// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Hider`: hides the edges behind one face.

use super::data::HlrData;
use super::edge_builder::{add_interference, process_complex, EdgeBuilder, EdgeInterferenceTool};
use crate::brep_top_adaptor::MapOfShapeTool;
use crate::hlralgo::Interference;
use crate::{Error, Result};
use occt_gp::precision;
use occt_topo::top_abs::{Orientation, State};

/// Hide(FI, MST). An edge that fails keeps what was hidden of it so far, and its error goes to `errors`; code that is
/// not ported stops everything. With `as_occt` the count of the crossings is not checked with rays.
pub fn hide(ds: &mut HlrData, fi: usize, mst: &mut MapOfShapeTool, as_occt: bool, errors: &mut Vec<Error>) -> Result<()> {
    ds.init_edge(fi, mst)?;
    if !ds.more_edge()? || ds.is_bad_face()? {
        return Ok(());
    }
    while ds.more_edge()? {
        occt_parallel::tick();
        let e = ds.edge();
        if let Err(err) = hide_edge(ds, e, as_occt) {
            if err.is_not_implemented() {
                return Err(err);
            }
            errors.push(err);
        }
        ds.next_edge(true)?;
    }
    Ok(())
}

/// The body of the loop over the edges.
fn hide_edge(ds: &mut HlrData, e: usize, as_occt: bool) -> Result<()> {
    let mut has_out = false;
    let mut hidden: Vec<Interference> = Vec::new();
    let mut on: Vec<Interference> = Vec::new();
    let eit = EdgeInterferenceTool::new(ds);
    ds.init_interference()?;
    while ds.more_interference() {
        occt_parallel::tick();
        if ds.rejected_interference()? {
            if ds.above_interference() && ds.simple_hiding_face() {
                has_out = true;
            }
        } else {
            let int = *ds.interference();
            match int.intersection.state {
                State::In => add_interference(&mut hidden, int),
                State::On => add_interference(&mut on, int),
                _ => {}
            }
        }
        ds.next_interference()?;
    }
    while drop_double_segment(&mut hidden) { occt_parallel::tick(); }

    if !on.is_empty() {
        process_complex(&mut on, ds)?;
        resolve_on(&mut on, &mut hidden);
    }

    let cuts: Vec<f64> = hidden.iter().chain(&on).map(|i| i.intersection.parameter).collect();
    let hiding = if hidden.is_empty() && on.is_empty() && !has_out {
        Hiding { all: matches!(ds.compare(e)?, State::In | State::On), parts: Vec::new(), asked: Vec::new() }
    } else {
        by_count(ds, e, &eit, &mut hidden, &mut on)?
    };
    // When a ray fails the count stands, and the error is told all the same.
    let checked = if as_occt { Ok(None) } else { checked(ds, e, cuts, &hiding) };
    let (hiding, failed) = match checked {
        Ok(better) => (better.unwrap_or(hiding), None),
        Err(err) => (hiding, Some(err)),
    };
    if hiding.all {
        ds.edges[e].status.hide_all();
    }
    for (p1, tol1, p2, tol2, on_boundary) in hiding.parts {
        ds.edges[e].status.hide(p1, tol1, p2, tol2, false, on_boundary);
    }
    if !on.is_empty() {
        let mut eb = EdgeBuilder::new(&eit, &on);
        for (state, on_boundary) in [(State::In, false), (State::On, true)] {
            for (p1, tol1, p2, tol2) in eb.parts(state) {
                ds.edges[e].status.hide(p1, tol1, p2, tol2, true, on_boundary);
            }
        }
    }
    failed.map_or(Ok(()), Err)
}

/// What one face hides of an edge: all, or parts, each with the tolerances of its ends and whether it lies on the border
/// of the face.
struct Hiding {
    all: bool,
    parts: Vec<(f64, f32, f64, f32, bool)>,
    /// Where rays were asked already, and whether the edge is behind the face there.
    asked: Vec<(f64, bool)>,
}

/// What the crossings say, behind the face (`hidden`) and on it.
fn by_count(ds: &mut HlrData, e: usize, eit: &EdgeInterferenceTool, hidden: &mut Vec<Interference>, on: &mut Vec<Interference>) -> Result<Hiding> {
    let mut hiding = Hiding { all: false, parts: Vec::new(), asked: Vec::new() };
    let mut found_hidden = false;
    if !hidden.is_empty() {
        process_complex(hidden, ds)?;
        let mut level = 0;
        if ds.simple_hiding_face() {
            drop_repeated(hidden);
        } else {
            level = ds.hiding_start_level(e, hidden, &mut hiding.asked)?;
        }
        drop_inside(hidden, level);
        if hidden.is_empty() {
            hiding.all = true;
        } else {
            found_hidden = true;
        }
    }
    if !hidden.is_empty() {
        let (mut pmin, mut pmax) = (f64::MAX, -f64::MAX);
        let all_int = hidden.len() > 1 && hidden.iter().all(|i| i.transition == Orientation::Internal);
        for i in hidden.iter() {
            let p = i.intersection.parameter;
            if p < pmin {
                pmin = p;
            }
            if p > pmax {
                pmax = p;
            }
        }
        let mut eb = EdgeBuilder::new(eit, hidden);
        for (state, on_boundary) in [(State::In, false), (State::On, true)] {
            for (mut p1, tol1, mut p2, tol2) in eb.parts(state) {
                if all_int && !on_boundary {
                    if p1 < pmin {
                        p1 = pmin;
                    }
                    if p2 > pmax {
                        p2 = pmax;
                    }
                }
                let behind = ds.classify(e, Some((p1 + p2) / 2.0))?.0 != State::Out;
                hiding.asked.push(((p1 + p2) / 2.0, behind));
                if behind {
                    hiding.parts.push((p1, tol1, p2, tol2, on_boundary));
                }
            }
        }
    }
    if !on.is_empty() {
        let level = if ds.simple_hiding_face() { 0 } else { ds.hiding_start_level(e, on, &mut hiding.asked)? };
        if level > 0 {
            drop_inside(on, level);
            if on.is_empty() && !found_hidden {
                hiding.all = true;
            }
        }
    }
    Ok(hiding)
}

/// What the crossings at `cuts` said, checked with rays from points between them; None when they agree. The place of an
/// outline is known to about a thousandth of the face, so of a line that runs nearer beside it some crossings are found
/// twice and others not at all, and the count goes wrong.
fn checked(ds: &mut HlrData, e: usize, mut cuts: Vec<f64>, counted: &Hiding) -> Result<Option<Hiding>> {
    // An edge of the face goes behind the face without a crossing where it runs along an outline, and other crossings may
    // not have been looked for.
    let unsure = ds.hides_itself() || ds.passed_over();
    let hidden_outline = ds.edges[e].outline && (counted.all || !counted.parts.is_empty());
    if !unsure && !hidden_outline && (ds.simple_hiding_face() || cuts.is_empty()) {
        return Ok(None);
    }
    let (start, tol_start, end, tol_end) = ds.edges[e].status.bounds();
    let length = end - start;
    if !(length > 0.0 && length < precision::infinite()) {
        return Ok(None);
    }
    let least = 1e-3 * length;
    cuts.retain(|p| *p > start + least && *p < end - least);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|b, a| *b - *a < least);
    cuts.insert(0, start);
    cuts.push(end);
    let by_count = |p: f64| counted.all || counted.parts.iter().any(|h| h.0 <= p && p <= h.2);
    // Places in every stretch, more of them in a long one.
    let places = |many: &'static [f64]| {
        let some = move |w: &[f64]| if w[1] - w[0] > 0.05 * length { many } else { &[0.5] };
        move |w: &[f64]| -> Vec<f64> { some(w).iter().map(|k| w[0] + (w[1] - w[0]) * k).collect() }
    };
    let mut right = counted.asked.iter().all(|(p, state)| *state == by_count(*p));
    let to_ask: Vec<f64> = if unsure || hidden_outline {
        cuts.windows(2).flat_map(places(&[0.1, 0.3, 0.92])).collect()
    } else {
        // The longest stretch that no ray was sent from yet.
        let new = |w: &&[f64]| !counted.asked.iter().any(|(p, _)| w[0] <= *p && *p <= w[1]);
        let longest = cuts.windows(2).filter(new).max_by(|a, b| (a[1] - a[0]).total_cmp(&(b[1] - b[0])));
        longest.map(|w| 0.5 * (w[0] + w[1])).into_iter().collect()
    };
    for p in to_ask {
        right = right && ds.is_behind(e, p, true)?.is_none_or(|state| state == by_count(p));
    }
    if right {
        return Ok(None);
    }

    let mut right = true;
    let mut behind = |p: f64| -> Result<bool> { Ok(ds.is_behind(e, p, false)?.unwrap_or(by_count(p))) };
    // Where the state changes or a crossing lies, and the state before it.
    let mut ends: Vec<(f64, bool)> = Vec::new();
    for w in cuts.windows(2) {
        let mut last: Option<(f64, bool)> = None;
        for p in places(&[0.08, 0.25, 0.42, 0.6, 0.76, 0.92])(w) {
            let state = behind(p)?;
            right &= state == by_count(p);
            if let Some((mut lo, was)) = last.filter(|l| l.1 != state) {
                let mut hi = p;
                while hi - lo > 1e-6 * length {
                    occt_parallel::tick();
                    let mid = 0.5 * (lo + hi);
                    if behind(mid)? == was {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                ends.push((0.5 * (lo + hi), was));
            }
            last = Some((p, state));
        }
        ends.push((w[1], last.is_some_and(|l| l.1)));
    }
    if right {
        return Ok(None);
    }
    let tol = ds.edges[e].tolerance;
    let mut hiding = Hiding { all: ends.iter().all(|x| x.1), parts: Vec::new(), asked: Vec::new() };
    let mut from = (start, tol_start);
    for (to, hidden) in ends {
        let to = (to, if to == end { tol_end } else { tol });
        if hidden && !hiding.all {
            match hiding.parts.last_mut() {
                Some(l) if l.2 == from.0 => (l.2, l.3) = to,
                _ => hiding.parts.push((from.0, from.1, to.0, to.1, false)),
            }
        }
        from = to;
    }
    Ok(Some(hiding))
}

/// The two ends of a segment along which the edge runs behind the border, where nothing changes at either: one
/// interference in the middle takes their place. False when there is no such pair.
fn drop_double_segment(hidden: &mut Vec<Interference>) -> bool {
    for i1 in 0..hidden.len() {
        let numseg1 = hidden[i1].intersection.seg_index;
        if numseg1 == 0 {
            continue;
        }
        for i2 in 0..hidden.len() {
            let (int1, int2) = (hidden[i1], hidden[i2]);
            if numseg1 + int2.intersection.seg_index != 0
                || int1.orientation != int2.orientation
                || int1.transition != int2.transition
            {
                continue;
            }
            let (stbef1, staft1) = int1.boundary.state_3d();
            if (stbef1, staft1) != int2.boundary.state_3d() || stbef1 == State::On || staft1 == State::On {
                continue;
            }
            let nind = match (int1.intersection.index, int2.intersection.index) {
                (a, 0) => a,
                (0, b) => b,
                (a, b) if a == b => a,
                _ => continue,
            };
            let inter = &mut hidden[i1];
            inter.intersection.seg_index = nind;
            inter.intersection.parameter = (int1.intersection.parameter + int2.intersection.parameter) * 0.5;
            inter.boundary_transition = Orientation::External;
            hidden.remove(i2);
            return true;
        }
    }
    false
}

/// The interferences on the face itself: by the states in space on both sides they go behind the face, stay on it, or
/// are dropped.
fn resolve_on(on: &mut Vec<Interference>, hidden: &mut Vec<Interference>) {
    let mut it = 0;
    while it < on.len() {
        occt_parallel::tick();
        let mut int = on[it];
        let (stbef, staft) = int.boundary.state_3d();
        // What takes the place in the list on the face, and what goes into the hidden one.
        let (mut stay, mut behind) = (None, None);
        match int.transition {
            Orientation::Forward => match staft {
                State::Out => {}
                State::In => behind = Some(int),
                _ => stay = Some(int),
            },
            Orientation::Reversed => match stbef {
                State::Out => {}
                State::In => behind = Some(int),
                _ => stay = Some(int),
            },
            Orientation::External => {}
            Orientation::Internal => {
                let with = |t: Orientation| Some(Interference { transition: t, ..int });
                match (stbef, staft) {
                    (State::In, State::In) => behind = Some(int),
                    (State::In, State::On) => {
                        stay = with(Orientation::Forward);
                        behind = with(Orientation::Reversed);
                    }
                    (State::In, State::Out) => behind = with(Orientation::Reversed),
                    (State::On, State::In) => {
                        stay = with(Orientation::Reversed);
                        behind = with(Orientation::Forward);
                    }
                    (State::On, State::Out) => stay = with(Orientation::Reversed),
                    (State::Out, State::In) => behind = with(Orientation::Forward),
                    (State::Out, State::On) => stay = with(Orientation::Forward),
                    (State::Out, State::Out) => {}
                    // OCCT would ask the same interference for ever when the state before is not known.
                    _ => stay = Some(int),
                }
            }
        }
        if let Some(b) = behind {
            add_interference(hidden, b);
        }
        match stay {
            Some(s) => {
                int = s;
                on[it] = int;
                it += 1;
            }
            None => {
                on.remove(it);
            }
        }
    }
}

/// Of two interferences in a row that both go in, or both go out, behind a simple face only one counts.
fn drop_repeated(hidden: &mut Vec<Interference>) {
    let mut to_remove = Vec::new();
    let mut prev = (Orientation::External, 0.0);
    for i in hidden.iter() {
        let p = i.intersection.parameter;
        if i.transition == prev.0 {
            match i.transition {
                Orientation::Forward => to_remove.push(p),
                Orientation::Reversed => to_remove.push(prev.1),
                _ => {}
            }
        }
        prev = (i.transition, p);
    }
    hidden.retain(|i| match to_remove.iter().position(|p| *p == i.intersection.parameter) {
        Some(k) => {
            to_remove.remove(k);
            false
        }
        None => true,
    });
}

/// Drops the interferences that lie behind the face already, `level` times at the start of the edge.
fn drop_inside(il: &mut Vec<Interference>, mut level: i32) {
    il.retain(|i| match i.transition {
        Orientation::Forward => {
            let keep = level <= 0;
            level += i.intersection.level;
            keep
        }
        Orientation::Reversed => {
            level -= i.intersection.level;
            level <= 0
        }
        _ => true,
    });
}
