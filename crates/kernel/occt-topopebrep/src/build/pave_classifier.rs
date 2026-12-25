// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_PaveClassifier.{hxx,cxx}`.

use occt_geom::GeomCurve;
use occt_gp::{elclib, precision};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Edge, Orientation, Shape, State};

use crate::build::{HLoop, LoopClassifier};
use crate::error::{Error, Result};

/// Compares vertices on an edge by their parameter and orientation.
#[derive(Clone, Debug)]
pub struct PaveClassifier {
    edge: Edge,
    edge_periodic: bool,
    first: f64,
    period: f64,
    same_parameters: bool,
    closed_vertices: bool,
    p1: f64,
    p2: f64,
    o1: Orientation,
    o2: Orientation,
    cas1: i32,
    cas2: i32,
}

impl PaveClassifier {
    /// `ClosedVertices(B)`.
    pub fn closed_vertices(&mut self, b: bool) {
        self.closed_vertices = b;
    }
}

impl LoopClassifier for PaveClassifier {
    /// `Compare`: the state of the vertex `l1` in the part of the edge that begins or ends at the vertex `l2`.
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State> {
        let (pv1, pv2) = (l1.get(), l2.get());
        let (Some(pv1), Some(pv2)) = (pv1.as_pave(), pv2.as_pave()) else {
            return Err(Error::Program("TopOpeBRepBuild_PaveClassifier::Compare"));
        };
        self.cas1 = 0;
        self.cas2 = 0;
        self.o1 = pv1.vertex().orientation();
        self.o2 = pv2.vertex().orientation();
        self.p1 = pv1.parameter();
        self.p2 = pv2.parameter();
        if self.edge_periodic {
            if self.to_adjust_on_periodic() {
                self.adjust_on_periodic();
            }
            Ok(self.compare_on_periodic())
        } else {
            Ok(self.compare_on_non_periodic())
        }
    }
}

impl PaveClassifier {
    /// `TopOpeBRepBuild_PaveClassifier(E)`.
    pub fn new(e: &Shape) -> Result<Self> {
        let edge = topods::edge(e)?;
        let mut c = Self {
            edge,
            edge_periodic: false,
            first: 0.0,
            period: 0.0,
            same_parameters: false,
            closed_vertices: false,
            p1: 0.0,
            p2: 0.0,
            o1: Orientation::Forward,
            o2: Orientation::Forward,
            cas1: 0,
            cas2: 0,
        };
        if bt::degenerated(&c.edge) {
            return Ok(c);
        }
        let (Some(curve), _, f, l) = bt::curve(&c.edge) else {
            return Ok(c);
        };
        if !curve.is_periodic() {
            return Ok(c);
        }
        let (v1, v2) = top_exp::vertices(&c.edge, false);
        c.first = f;
        if !v1.is_null() && !v2.is_null() {
            c.period = curve.last_parameter() - curve.first_parameter();
            c.same_parameters = v1.is_same(&v2);
            c.edge_periodic = c.same_parameters;
            if c.same_parameters {
                c.first = bt::parameter(&v1, &c.edge)?;
            }
        } else {
            c.period = l - f;
            c.edge_periodic = true;
            c.same_parameters = false;
        }
        Ok(c)
    }

    pub fn compare_on_non_periodic(&self) -> State {
        // Does the kept part lie below the second vertex?
        let lower = match self.o2 {
            Orientation::Forward => false,
            Orientation::Reversed => true,
            Orientation::Internal => return State::In,
            Orientation::External => return State::Out,
        };
        let inside = if self.p1 == self.p2 {
            self.o1 == self.o2
        } else if self.p1 < self.p2 {
            lower
        } else {
            !lower
        };
        if inside {
            State::In
        } else {
            State::Out
        }
    }

    /// `AdjustCase(p1, o, first, period, tol, cas)`: the parameter in the period that starts at `first`, and which case
    /// applied.
    pub fn adjust_case(p1: f64, o: Orientation, first: f64, period: f64, tol: f64) -> (f64, i32) {
        if (p1 - first).abs() < tol {
            if o == Orientation::Reversed {
                (p1 + period, 1)
            } else {
                (p1, 2)
            }
        } else {
            let last = first + period;
            if (p1 - last).abs() < tol {
                (p1, 3)
            } else {
                (elclib::in_period(p1, first, last), 4)
            }
        }
    }

    pub fn adjust_on_periodic(&mut self) {
        if !self.to_adjust_on_periodic() {
            return;
        }
        let tol = precision::p_confusion();
        if self.same_parameters {
            (self.p1, self.cas1) = Self::adjust_case(self.p1, self.o1, self.first, self.period, tol);
            (self.p2, self.cas2) = Self::adjust_case(self.p2, self.o2, self.first, self.period, tol);
        } else if self.o1 != self.o2 {
            if self.o1 == Orientation::Forward {
                (self.p2, self.cas2) = Self::adjust_case(self.p2, self.o2, self.p1, self.period, tol);
            }
            if self.o2 == Orientation::Forward {
                (self.p1, self.cas1) = Self::adjust_case(self.p1, self.o1, self.p2, self.period, tol);
            }
        }
    }

    pub fn to_adjust_on_periodic(&self) -> bool {
        self.same_parameters || self.o1 != self.o2
    }

    pub fn compare_on_periodic(&mut self) -> State {
        if self.to_adjust_on_periodic() {
            return self.compare_on_non_periodic();
        }
        self.cas1 = match self.o1 {
            Orientation::Forward => 5,
            Orientation::Reversed => 6,
            _ => 7,
        };
        self.cas2 = self.cas1;
        State::Out
    }

    /// `SetFirstParameter(P)`: where the period starts.
    pub fn set_first_parameter(&mut self, p: f64) {
        self.first = p;
        self.same_parameters = true;
    }
}
