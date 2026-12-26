// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_AreaBuilder.{hxx,cxx}`.

use occt_topo::State;

use crate::build::{HLoop, ListOfLoop, LoopClassifier, LoopEnum, Loops};
use crate::error::{Error, Result};

/// Puts the loops of a set together to areas: each area is the list of the loops that bound it.
#[derive(Clone, Debug, Default)]
pub struct AreaBuilder {
    pub(crate) area: Vec<ListOfLoop>,
    /// The place of `myAreaIterator` in `area`.
    pub(crate) area_index: usize,
    /// The place of `myLoopIterator` in the current area.
    pub(crate) loop_index: usize,
    pub(crate) unknown_raise: bool,
}

impl AreaBuilder {
    /// `TopOpeBRepBuild_AreaBuilder()`.
    pub fn new() -> Self {
        Self::default()
    }
}

impl AreaBuilder {
    /// `CompareLoopWithListOfLoop`: the state of the loop `l` in the area `lol`. `what` says which loops of the area
    /// count. OUT when the area is empty or `l` is outside one of them; UNKNOWN when nothing counts.
    pub fn compare_loop_with_list_of_loop(
        &self,
        lc: &mut dyn LoopClassifier,
        l: &HLoop,
        lol: &[HLoop],
        what: LoopEnum,
    ) -> Result<State> {
        if lol.is_empty() {
            return Ok(State::Out);
        }
        let mut state = State::Unknown;
        for cur_l in lol {
            let to_test = match what {
                LoopEnum::AnyLoop => true,
                LoopEnum::Boundary => cur_l.get().is_shape(),
                LoopEnum::Block => !cur_l.get().is_shape(),
            };
            if to_test {
                state = lc.compare(l, cur_l)?;
                if state == State::Out {
                    break;
                }
            }
        }
        Ok(state)
    }

    /// `Atomize`: gives an unknown state a new value. (The check of `myUNKNOWNRaise` is not in OCCT's release build.)
    pub fn atomize(&self, state: &mut State, newstate: State) {
        if !self.unknown_raise {
            *state = newstate;
        }
    }

    /// Is the first loop inside the second? An unknown state counts as inside.
    fn is_inside(&self, lc: &mut dyn LoopClassifier, l1: &HLoop, l2: &HLoop) -> Result<bool> {
        let mut state = lc.compare(l1, l2)?;
        if state == State::Unknown {
            self.atomize(&mut state, State::In);
        }
        Ok(state == State::In)
    }

    /// `InitAreaBuilder`. C++ default: `force_class` = false.
    pub fn init_area_builder(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<()> {
        self.make_areas(ls, lc, force_class)?;
        self.init_area();
        Ok(())
    }

    /// The body of `InitAreaBuilder`: puts the loops into areas, and gives back the boundary loops that are in none.
    /// `force_class`: a shape is treated like a block of elements.
    pub(crate) fn make_areas(
        &mut self,
        ls: &mut dyn Loops,
        lc: &mut dyn LoopClassifier,
        force_class: bool,
    ) -> Result<ListOfLoop> {
        let mut boundaryloops = ListOfLoop::new();
        self.area.clear();
        ls.init_loop()?;
        while ls.more_loop() {
            occt_parallel::tick();
            let l = ls.current_loop()?;
            let as_block = !l.get().is_shape() || force_class;
            let what = if as_block { LoopEnum::AnyLoop } else { LoopEnum::Block };
            // The first area the loop lies in.
            let mut inside = None;
            for (i, a_area) in self.area.iter().enumerate() {
                if a_area.is_empty() {
                    continue;
                }
                let mut state = self.compare_loop_with_list_of_loop(lc, &l, a_area, what)?;
                if state == State::Unknown {
                    self.atomize(&mut state, State::In);
                }
                if state == State::In {
                    inside = Some(i);
                    break;
                }
            }
            match inside {
                Some(i) if !as_block => self.area[i].push(l),
                None if !as_block => boundaryloops.push(l),
                Some(i) => {
                    // The loops of the area that are outside the new one leave it.
                    let mut removed_loops = ListOfLoop::new();
                    let mut kept = ListOfLoop::new();
                    let mut all_shape = true;
                    for cur_l in std::mem::take(&mut self.area[i]) {
                        let mut state = lc.compare(&cur_l, &l)?;
                        if state == State::Unknown {
                            self.atomize(&mut state, State::In);
                        }
                        if state == State::Out {
                            all_shape = all_shape && cur_l.get().is_shape();
                            removed_loops.push(cur_l);
                        } else {
                            kept.push(cur_l);
                        }
                    }
                    kept.push(l);
                    self.area[i] = kept;
                    if !removed_loops.is_empty() {
                        if all_shape {
                            boundaryloops.append(&mut removed_loops);
                        } else {
                            self.area.push(removed_loops);
                        }
                    }
                }
                None => {
                    // A new area, with the boundary loops that lie in it.
                    let mut new_area = vec![l.clone()];
                    let mut others = ListOfLoop::new();
                    for lb in boundaryloops {
                        if self.is_inside(lc, &lb, &l)? && self.is_inside(lc, &l, &lb)? {
                            new_area.push(lb);
                        } else {
                            others.push(lb);
                        }
                    }
                    boundaryloops = others;
                    self.area.push(new_area);
                }
            }
            ls.next_loop()?;
        }
        Ok(boundaryloops)
    }

    /// `InitArea`: the number of areas.
    pub fn init_area(&mut self) -> i32 {
        self.area_index = 0;
        self.init_loop();
        self.area.len() as i32
    }

    pub fn more_area(&self) -> bool {
        self.area_index < self.area.len()
    }

    pub fn next_area(&mut self) {
        self.area_index += 1;
        self.init_loop();
    }

    /// `InitLoop`: the number of loops of the current area.
    pub fn init_loop(&mut self) -> i32 {
        self.loop_index = 0;
        self.area.get(self.area_index).map_or(0, |a| a.len() as i32)
    }

    pub fn more_loop(&self) -> bool {
        self.area.get(self.area_index).is_some_and(|a| self.loop_index < a.len())
    }

    pub fn next_loop(&mut self) {
        self.loop_index += 1;
    }

    /// `Loop()`.
    pub fn current_loop(&self) -> Result<HLoop> {
        let l = self.area.get(self.area_index).and_then(|a| a.get(self.loop_index)).cloned();
        l.ok_or(Error::NoSuchObject("TopOpeBRepBuild_AreaBuilder::Loop"))
    }
}
