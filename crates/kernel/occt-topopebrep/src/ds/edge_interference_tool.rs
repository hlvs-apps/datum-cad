// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_EdgeInterferenceTool.{hxx,cxx}`.

use occt_classify::top_trans::CurveTransition;
use occt_gp::Dir;
use occt_topo::brep::tool as brep_tool;
use occt_topo::topods::{self, Iterator as TopoIterator};
use occt_topo::{Orientation, Shape, ShapeEnum, State};

use crate::ds::{HInterference, Point};
use crate::error::{Error, Result};
use crate::tool::shape_tool;

/// Computes the transition of an edge at a point or vertex from the edges that meet there on a face.
#[derive(Clone, Debug)]
pub struct EdgeInterferenceTool {
    edge_orientation: Orientation,
    edge_oriented: i32,
    tool: CurveTransition,
}

impl Default for EdgeInterferenceTool {
    /// `TopOpeBRepDS_EdgeInterferenceTool()`. The C++ leaves the orientation unwritten.
    fn default() -> Self {
        Self { edge_orientation: Orientation::Forward, edge_oriented: 0, tool: CurveTransition::default() }
    }
}

fn is_int_ext(o: Orientation) -> bool {
    matches!(o, Orientation::Internal | Orientation::External)
}

/// `Parameter(I)`: the static function of the C++ file.
fn parameter(i: &HInterference) -> Result<f64> {
    let i = i.get();
    if let Some(e) = i.as_edge_vertex() {
        Ok(e.parameter())
    } else if let Some(c) = i.as_curve_point() {
        Ok(c.parameter())
    } else {
        Err(Error::Program("TopOpeBRepDS_EdgeInterferenceTool1"))
    }
}

impl EdgeInterferenceTool {
    pub fn new() -> Self {
        Self::default()
    }

    /// `TopOpeBRepDS_EdgeInterferenceTool::Init`, TopOpeBRepDS_EdgeInterferenceTool.cxx line 54.
    pub fn init(&mut self, e: &Shape, i: &HInterference) -> Result<()> {
        self.edge_orientation = e.orientation();
        self.edge_oriented = i.get().support();

        // The orientation of E, the edge that holds the interference, is not taken into account.
        if is_int_ext(self.edge_orientation) {
            return Ok(());
        }

        // The first oriented edge is kept, to be the support of the resulting interference.
        // par = parameter on the crossed edge
        let par = parameter(i)?;
        let (mut t, mut n) = (Dir::default(), Dir::default());
        let mut c = 0.0;
        shape_tool::edge_data_of_edge(e, par, &mut t, &mut n, &mut c)?;
        self.tool.reset_full(t, n, c);
        Ok(())
    }

    /// `TopOpeBRepDS_EdgeInterferenceTool::Add(E, V, I)`, TopOpeBRepDS_EdgeInterferenceTool.cxx line 79: at a vertex.
    pub fn add_at_vertex(&mut self, e: &Shape, v: &Shape, i: &HInterference) -> Result<()> {
        if is_int_ext(e.orientation()) {
            return Ok(());
        }

        // The first interference on an oriented edge: Init
        if is_int_ext(self.edge_orientation) {
            return self.init(e, i);
        }

        // Is V a vertex of E?
        let mut oritan = None;
        let mut it = TopoIterator::new(e, false, true);
        while it.more() {
            occt_parallel::tick();
            if it.value().is_same(v) {
                oritan = Some(it.value().orientation());
                break;
            }
            it.next();
        }
        let Some(oritan) = oritan else {
            return Ok(());
        };
        let par = brep_tool::parameter(&topods::vertex(v)?, &topods::edge(e)?)?;
        self.compare(e, par, i, oritan)
    }

    /// `TopOpeBRepDS_EdgeInterferenceTool::Add(E, P, I)`, TopOpeBRepDS_EdgeInterferenceTool.cxx line 128: at a point,
    /// which the C++ does not use.
    pub fn add_at_point(&mut self, e: &Shape, _p: &Point, i: &HInterference) -> Result<()> {
        if is_int_ext(e.orientation()) {
            return Ok(());
        }

        // The first interference on an oriented edge: Init
        if is_int_ext(self.edge_orientation) {
            return self.init(e, i);
        }

        let par = parameter(i)?;
        self.compare(e, par, i, Orientation::Internal)
    }

    fn compare(&mut self, e: &Shape, par: f64, i: &HInterference, oritan: Orientation) -> Result<()> {
        let (mut t, mut n) = (Dir::default(), Dir::default());
        let mut c = 0.0;
        let tol = shape_tool::edge_data_of_edge(e, par, &mut t, &mut n, &mut c)?;
        let oriloc = i.get().transition().orientation(State::In);
        self.tool.compare(tol, &t, &n, c, oriloc, oritan);
        Ok(())
    }

    /// `TopOpeBRepDS_EdgeInterferenceTool::Transition`, TopOpeBRepDS_EdgeInterferenceTool.cxx line 158.
    pub fn transition(&self, i: &HInterference) {
        i.change(|i| {
            let (before, after) = match self.edge_orientation {
                Orientation::Internal => (State::In, State::In),
                Orientation::External => (State::Out, State::Out),
                _ => {
                    i.set_support(self.edge_oriented);
                    (self.tool.state_before(), self.tool.state_after())
                }
            };
            i.change_transition().set(before, after, ShapeEnum::Face, ShapeEnum::Face);
        });
    }
}
