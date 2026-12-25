// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ShapeWithState.{hxx,cxx}`.

use occt_topo::{Shape, State};

/// A shape split into its parts inside, outside and on another.
#[derive(Clone, Debug)]
pub struct ShapeWithState {
    part_in: Vec<Shape>,
    part_out: Vec<Shape>,
    part_on: Vec<Shape>,
    state: State,
    is_splitted: bool,
}

impl Default for ShapeWithState {
    /// `TopOpeBRepDS_ShapeWithState()`.
    fn default() -> Self {
        Self {
            part_in: Vec::new(),
            part_out: Vec::new(),
            part_on: Vec::new(),
            state: State::Unknown,
            is_splitted: false,
        }
    }
}

impl ShapeWithState {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn part(&self, state: State) -> &[Shape] {
        match state {
            State::In => &self.part_in,
            State::Out => &self.part_out,
            State::On => &self.part_on,
            State::Unknown => &[],
        }
    }

    pub fn add_part(&mut self, shape: &Shape, state: State) {
        self.add_parts(std::slice::from_ref(shape), state);
    }

    pub fn add_parts(&mut self, shapes: &[Shape], state: State) {
        match state {
            State::In => self.part_in.extend_from_slice(shapes),
            State::Out => self.part_out.extend_from_slice(shapes),
            State::On => self.part_on.extend_from_slice(shapes),
            State::Unknown => {}
        }
    }

    pub fn set_state(&mut self, state: State) {
        self.state = state;
    }

    pub fn state(&self) -> State {
        self.state
    }

    pub fn set_is_splitted(&mut self, b: bool) {
        self.is_splitted = b;
    }

    pub fn is_splitted(&self) -> bool {
        self.is_splitted
    }
}
