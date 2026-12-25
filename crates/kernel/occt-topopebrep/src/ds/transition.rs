// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Transition.{hxx,cxx}`.

use occt_topo::{Orientation, ShapeEnum, State};

use crate::error::{Error, Result};

/// The states before and after an interference, and the shapes and indices they refer to.
///
/// The C++ names its setters like its getters: here a setter starts with `set_`. The default of a shape argument is
/// `TopAbs_FACE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transition {
    state_before: State,
    state_after: State,
    shape_before: ShapeEnum,
    shape_after: ShapeEnum,
    index_before: i32,
    index_after: i32,
}

impl Default for Transition {
    fn default() -> Self {
        Self::new()
    }
}

impl Transition {
    /// `TopOpeBRepDS_Transition()`.
    pub fn new() -> Self {
        Self::from_states(State::Unknown, State::Unknown, ShapeEnum::Face, ShapeEnum::Face)
    }

    /// `TopOpeBRepDS_Transition(StateBefore, StateAfter, ShapeBefore, ShapeAfter)`.
    pub fn from_states(before: State, after: State, shape_before: ShapeEnum, shape_after: ShapeEnum) -> Self {
        Self { state_before: before, state_after: after, shape_before, shape_after, index_before: 0, index_after: 0 }
    }

    /// `TopOpeBRepDS_Transition(TopAbs_Orientation)`.
    pub fn from_orientation(o: Orientation) -> Self {
        let mut t = Self::new();
        t.set_orientation(o);
        t
    }

    /// `Set(StateBefore, StateAfter, ShapeBefore, ShapeAfter)`.
    pub fn set(&mut self, before: State, after: State, shape_before: ShapeEnum, shape_after: ShapeEnum) {
        self.state_before = before;
        self.state_after = after;
        self.shape_before = shape_before;
        self.shape_after = shape_after;
    }

    /// `StateBefore(S)`.
    pub fn set_state_before(&mut self, s: State) {
        self.state_before = s;
    }

    /// `StateAfter(S)`.
    pub fn set_state_after(&mut self, s: State) {
        self.state_after = s;
    }

    /// `ShapeBefore(SE)`.
    pub fn set_shape_before(&mut self, s: ShapeEnum) {
        self.shape_before = s;
    }

    /// `ShapeAfter(SE)`.
    pub fn set_shape_after(&mut self, s: ShapeEnum) {
        self.shape_after = s;
    }

    /// `Before(S, ShapeBefore)`.
    pub fn set_before(&mut self, s: State, shape: ShapeEnum) {
        self.state_before = s;
        self.shape_before = shape;
    }

    /// `After(S, ShapeAfter)`.
    pub fn set_after(&mut self, s: State, shape: ShapeEnum) {
        self.state_after = s;
        self.shape_after = shape;
    }

    /// `Index(I)`.
    pub fn set_index(&mut self, i: i32) {
        self.index_before = i;
        self.index_after = i;
    }

    /// `IndexBefore(I)`.
    pub fn set_index_before(&mut self, i: i32) {
        self.index_before = i;
    }

    /// `IndexAfter(I)`.
    pub fn set_index_after(&mut self, i: i32) {
        self.index_after = i;
    }

    pub fn before(&self) -> State {
        self.state_before
    }

    pub fn on_before(&self) -> ShapeEnum {
        self.shape_before
    }

    pub fn after(&self) -> State {
        self.state_after
    }

    pub fn on_after(&self) -> ShapeEnum {
        self.shape_after
    }

    pub fn shape_before(&self) -> ShapeEnum {
        self.shape_before
    }

    pub fn shape_after(&self) -> ShapeEnum {
        self.shape_after
    }

    /// `Index()`: an error when the two indices differ.
    pub fn index(&self) -> Result<i32> {
        if self.index_after != self.index_before {
            return Err(Error::Failure("Transition::Index() on different shapes"));
        }
        Ok(self.index_before)
    }

    pub fn index_before(&self) -> i32 {
        self.index_before
    }

    pub fn index_after(&self) -> i32 {
        self.index_after
    }

    /// `Set(TopAbs_Orientation)`.
    pub fn set_orientation(&mut self, o: Orientation) {
        let (before, after) = match o {
            Orientation::Forward => (State::Out, State::In),
            Orientation::Reversed => (State::In, State::Out),
            Orientation::Internal => (State::In, State::In),
            Orientation::External => (State::Out, State::Out),
        };
        self.state_before = before;
        self.state_after = after;
    }

    /// `Orientation(S, T = TopAbs_FACE)`; the C++ does not use `T`.
    pub fn orientation(&self, s: State) -> Orientation {
        if self.state_before == State::On || self.state_after == State::On {
            self.orientation_on(s)
        } else if self.state_before == s {
            if self.state_after == s {
                Orientation::Internal
            } else {
                Orientation::Reversed
            }
        } else if self.state_after == s {
            Orientation::Forward
        } else {
            Orientation::External
        }
    }

    /// `OrientationON(S, T)`; the C++ does not use `T`.
    fn orientation_on(&self, s: State) -> Orientation {
        if self.state_before == State::On && self.state_after == State::On {
            match s {
                State::In => Orientation::Internal,
                State::Out => Orientation::External,
                State::On => Orientation::Internal,
                State::Unknown => Orientation::Forward,
            }
        } else if self.state_before == State::On {
            if self.state_after == s {
                Orientation::Forward
            } else {
                Orientation::Reversed
            }
        } else if self.state_after == State::On {
            if self.state_before == s {
                Orientation::Reversed
            } else {
                Orientation::Forward
            }
        } else {
            Orientation::Forward
        }
    }

    /// `Complement()`.
    pub fn complement(&self) -> Self {
        let mut t = Self::new();
        t.index_before = self.index_before;
        t.index_after = self.index_after;

        if (self.state_before == State::Unknown && self.state_after == State::Unknown)
            || self.state_before == State::On
            || self.state_after == State::On
        {
            t.set(self.state_after, self.state_before, self.shape_after, self.shape_before);
        } else {
            let (before, after) = match self.orientation(State::In) {
                Orientation::Forward => (State::In, State::Out),
                Orientation::Reversed => (State::Out, State::In),
                Orientation::External => (State::In, State::In),
                Orientation::Internal => (State::Out, State::Out),
            };
            t.set(before, after, self.shape_before, self.shape_after);
        }
        t
    }

    /// `IsUnknown()`.
    pub fn is_unknown(&self) -> bool {
        self.state_before == State::Unknown && self.state_after == State::Unknown
    }
}
