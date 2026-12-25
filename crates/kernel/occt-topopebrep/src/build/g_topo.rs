// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GTopo.{hxx,cxx}`. The functions that dump are left out.

use occt_topo::{ShapeEnum, State};

use crate::ds::Config;
use crate::error::{Error, Result};

/// Which parts of two shapes a boolean keeps, by the state of each to the other (in, on, out).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GTopo {
    cases: [[bool; 3]; 3],
    t1: ShapeEnum,
    t2: ShapeEnum,
    config1: Config,
    config2: Config,
    reverse_force: bool,
    reverse_value: bool,
}

impl Default for GTopo {
    /// `TopOpeBRepBuild_GTopo()` and `Reset()`.
    fn default() -> Self {
        Self {
            cases: [[false; 3]; 3],
            t1: ShapeEnum::Shape,
            t2: ShapeEnum::Shape,
            config1: Config::UnshGeometry,
            config2: Config::UnshGeometry,
            reverse_force: false,
            reverse_value: false,
        }
    }
}

impl GTopo {
    /// `TopOpeBRepBuild_GTopo(II, IN, IO, NI, NN, NO, OI, ON, OO, t1, t2, C1, C2)`; `cases` holds the first nine by
    /// rows, `I` in, `N` on, `O` out.
    pub fn new(cases: [[bool; 3]; 3], t1: ShapeEnum, t2: ShapeEnum, c1: Config, c2: Config) -> Self {
        Self { cases, t1, t2, config1: c1, config2: c2, reverse_force: false, reverse_value: false }
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `Set(II, IN, IO, NI, NN, NO, OI, ON, OO)`.
    pub fn set(&mut self, cases: [[bool; 3]; 3]) {
        self.cases = cases;
    }

    /// `Type(t1, t2)`.
    pub fn types(&self) -> (ShapeEnum, ShapeEnum) {
        (self.t1, self.t2)
    }

    pub fn change_type(&mut self, t1: ShapeEnum, t2: ShapeEnum) {
        self.t1 = t1;
        self.t2 = t2;
    }

    pub fn config1(&self) -> Config {
        self.config1
    }

    pub fn config2(&self) -> Config {
        self.config2
    }

    pub fn change_config(&mut self, c1: Config, c2: Config) {
        self.config1 = c1;
        self.config2 = c2;
    }

    /// `Value(I1, I2)`: indices 0 to 2.
    pub fn value(&self, i1: usize, i2: usize) -> Result<bool> {
        let row = self.cases.get(i1).ok_or(Error::OutOfRange("TopOpeBRepBuild_GTopo::Value"))?;
        row.get(i2).copied().ok_or(Error::OutOfRange("TopOpeBRepBuild_GTopo::Value"))
    }

    /// `Value(s1, s2)`.
    pub fn value_of_states(&self, s1: State, s2: State) -> Result<bool> {
        self.value(self.g_index(s1)?, self.g_index(s2)?)
    }

    /// `Value(II)`: 0 to 8, row by row; another index means 0, as in the C++.
    pub fn value_of_index(&self, ii: usize) -> Result<bool> {
        let (i1, i2) = self.index(ii);
        self.value(i1, i2)
    }

    /// `ChangeValue(i1, i2, b)`.
    pub fn change_value(&mut self, i1: usize, i2: usize, b: bool) -> Result<()> {
        let v = self.cases.get_mut(i1).and_then(|r| r.get_mut(i2));
        *v.ok_or(Error::OutOfRange("TopOpeBRepBuild_GTopo::ChangeValue"))? = b;
        Ok(())
    }

    /// `ChangeValue(s1, s2, b)`.
    pub fn change_value_of_states(&mut self, s1: State, s2: State, b: bool) -> Result<()> {
        self.change_value(self.g_index(s1)?, self.g_index(s2)?, b)
    }

    pub fn g_index(&self, s: State) -> Result<usize> {
        match s {
            State::In => Ok(0),
            State::On => Ok(1),
            State::Out => Ok(2),
            State::Unknown => Err(Error::Program("GIndex : bad input")),
        }
    }

    pub fn g_state(&self, i: usize) -> Result<State> {
        match i {
            0 => Ok(State::In),
            1 => Ok(State::On),
            2 => Ok(State::Out),
            _ => Err(Error::Program("GState : bad input")),
        }
    }

    /// `Index(II, i1, i2)`.
    pub fn index(&self, ii: usize) -> (usize, usize) {
        if ii <= 8 {
            (ii / 3, ii % 3)
        } else {
            (0, 0)
        }
    }

    /// `StatesON(s1, s2)`.
    pub fn states_on(&self) -> Result<(State, State)> {
        let s1 = if self.value_of_states(State::On, State::In)? {
            State::In
        } else if self.value_of_states(State::On, State::Out)? {
            State::Out
        } else {
            State::Unknown
        };
        let s2 = if self.value_of_states(State::In, State::On)? {
            State::In
        } else if self.value_of_states(State::Out, State::On)? {
            State::Out
        } else {
            State::Unknown
        };
        if s1 == State::Unknown || s2 == State::Unknown {
            return Err(Error::Program("Gtopo : StatesON incorrect"));
        }
        Ok((s1, s2))
    }

    pub fn is_to_reverse1(&self) -> Result<bool> {
        if self.reverse_force {
            return Ok(self.reverse_value);
        }
        let (s1, s2) = self.states_on()?;
        Ok(s1 == State::In && s2 != State::In)
    }

    pub fn is_to_reverse2(&self) -> Result<bool> {
        if self.reverse_force {
            return Ok(self.reverse_value);
        }
        let (s1, s2) = self.states_on()?;
        Ok(s2 == State::In && s1 != State::In)
    }

    pub fn set_reverse(&mut self, rev: bool) {
        self.reverse_force = true;
        self.reverse_value = rev;
    }

    pub fn reverse(&self) -> Result<bool> {
        if self.reverse_force {
            return Ok(self.reverse_value);
        }
        Err(Error::Program("GTopo::ReverseValue undefined"))
    }

    pub fn copy_permuted(&self) -> Self {
        let mut g = Self::new([[false; 3]; 3], self.t2, self.t1, self.config2, self.config1);
        for (i, row) in self.cases.iter().enumerate() {
            for (j, &b) in row.iter().enumerate() {
                g.cases[j][i] = b;
            }
        }
        if self.reverse_force {
            g.set_reverse(self.reverse_value);
        }
        g
    }
}
