// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Hider`: hides the edges behind one face.

use super::data::HlrData;
use super::edge_builder::{add_interference, process_complex, EdgeBuilder, EdgeInterferenceTool};
use crate::brep_top_adaptor::MapOfShapeTool;
use crate::hlralgo::Interference;
use crate::{Error, Result};
use occt_topo::top_abs::{Orientation, State};

/// Hide(FI, MST). An edge that fails keeps what was hidden of it so far, and its error goes to `errors`; code that is
/// not ported stops everything.
pub fn hide(ds: &mut HlrData, fi: usize, mst: &mut MapOfShapeTool, errors: &mut Vec<Error>) -> Result<()> {
    ds.init_edge(fi, mst)?;
    if !ds.more_edge()? || ds.is_bad_face()? {
        return Ok(());
    }
    while ds.more_edge()? {
        let e = ds.edge();
        if let Err(err) = hide_edge(ds, e) {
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
fn hide_edge(ds: &mut HlrData, e: usize) -> Result<()> {
    let mut has_out = false;
    let mut hidden: Vec<Interference> = Vec::new();
    let mut on: Vec<Interference> = Vec::new();
    let eit = EdgeInterferenceTool::new(ds);
    ds.init_interference()?;
    while ds.more_interference() {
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
    while drop_double_segment(&mut hidden) {}

    if !on.is_empty() {
        process_complex(&mut on, ds)?;
        resolve_on(&mut on, &mut hidden);
    }

    if hidden.is_empty() && on.is_empty() && !has_out {
        if matches!(ds.compare(e)?, State::In | State::On) {
            ds.edges[e].status.hide_all();
        }
        return Ok(());
    }
    let mut found_hidden = false;
    if !hidden.is_empty() {
        process_complex(&mut hidden, ds)?;
        let mut level = 0;
        if ds.simple_hiding_face() {
            drop_repeated(&mut hidden);
        } else {
            level = ds.hiding_start_level(e, &hidden)?;
        }
        drop_inside(&mut hidden, level);
        if hidden.is_empty() {
            ds.edges[e].status.hide_all();
        } else {
            found_hidden = true;
        }
    }
    if !hidden.is_empty() {
        let (mut pmin, mut pmax) = (f64::MAX, -f64::MAX);
        let all_int = hidden.len() > 1 && hidden.iter().all(|i| i.transition == Orientation::Internal);
        for i in &hidden {
            let p = i.intersection.parameter;
            if p < pmin {
                pmin = p;
            }
            if p > pmax {
                pmax = p;
            }
        }
        let mut eb = EdgeBuilder::new(&eit, &hidden);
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
                if ds.classify(e, Some((p1 + p2) / 2.0))?.0 != State::Out {
                    ds.edges[e].status.hide(p1, tol1, p2, tol2, false, on_boundary);
                }
            }
        }
    }
    if !on.is_empty() {
        let level = if ds.simple_hiding_face() { 0 } else { ds.hiding_start_level(e, &on)? };
        if level > 0 {
            drop_inside(&mut on, level);
            if on.is_empty() && !found_hidden {
                ds.edges[e].status.hide_all();
            }
        }
    }
    if !on.is_empty() {
        let mut eb = EdgeBuilder::new(&eit, &on);
        for (state, on_boundary) in [(State::In, false), (State::On, true)] {
            for (p1, tol1, p2, tol2) in eb.parts(state) {
                ds.edges[e].status.hide(p1, tol1, p2, tol2, true, on_boundary);
            }
        }
    }
    Ok(())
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
