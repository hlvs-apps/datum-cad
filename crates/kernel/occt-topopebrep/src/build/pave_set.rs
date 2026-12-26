// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_PaveSet.{hxx,cxx}`.

use occt_gp::precision;
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, topods, Edge, Explorer, Orientation, Shape, ShapeEnum};

use crate::build::{HLoop, HPave, Loops, Pave};
use crate::error::{Error, Result};

/// The vertices on an edge, sorted by their parameter: a `TopOpeBRepBuild_LoopSet` that overrides all of it.
#[derive(Clone, Debug)]
pub struct PaveSet {
    edge: Edge,
    vertices: Vec<HPave>,
    /// The place of `myVerticesIt` in `vertices`.
    vertices_index: usize,
    has_equal_parameters: bool,
    equal_parameters: f64,
    closed: bool,
    prepare_done: bool,
    remove_pv: bool,
}

impl PaveSet {
    /// `TopOpeBRepBuild_PaveSet(E)`.
    pub fn new(e: &Shape) -> Result<Self> {
        Ok(Self {
            edge: topods::edge(e)?,
            vertices: Vec::new(),
            vertices_index: 0,
            has_equal_parameters: false,
            equal_parameters: 0.0,
            closed: false,
            prepare_done: false,
            remove_pv: true,
        })
    }

    pub fn remove_pv(&mut self, b: bool) {
        self.remove_pv = b;
    }

    /// `Append(PV)`.
    pub fn append(&mut self, pv: HPave) {
        self.vertices.push(pv);
        self.prepare_done = false;
    }

    /// `Edge()`.
    pub fn edge(&self) -> &Edge {
        &self.edge
    }

    pub fn equal_parameters(&self) -> f64 {
        if self.has_equal_parameters {
            self.equal_parameters
        } else {
            0.0
        }
    }
}

impl Loops for PaveSet {
    fn init_loop(&mut self) -> Result<()> {
        if !self.prepare_done {
            self.prepare()?;
        }
        self.vertices_index = 0;
        Ok(())
    }

    fn more_loop(&self) -> bool {
        self.vertices_index < self.vertices.len()
    }

    fn next_loop(&mut self) -> Result<()> {
        self.vertices_index += 1;
        Ok(())
    }

    fn current_loop(&self) -> Result<HLoop> {
        self.vertices.get(self.vertices_index).cloned().ok_or(Error::NoSuchObject("TopOpeBRepBuild_PaveSet::Loop"))
    }
}

/// The vertex and the parameter of a pave.
fn vertex_and_parameter(pv: &HPave) -> Result<(Shape, f64)> {
    let l = pv.get();
    let pave = l.as_pave().ok_or(Error::Program("TopOpeBRepBuild_PaveSet: a loop that is no pave"))?;
    Ok((pave.vertex().clone(), pave.parameter()))
}

/// `FUN_islook`: are the ends of the edge apart?
fn fun_islook(e: &Edge) -> Result<bool> {
    let (v1, v2) = top_exp::vertices(e, false);
    if v1.is_null() || v2.is_null() {
        return Err(Error::NullObject("FUN_islook"));
    }
    Ok(bt::pnt(&v1).distance(&bt::pnt(&v2)).abs() > 1.0e-8)
}

impl PaveSet {
    /// `SortPave`: appends the paves by their parameter; then those before the first FORWARD one go to the end.
    pub fn sort_pave(list: &[HPave], sorted_list: &mut Vec<HPave>) -> Result<()> {
        let mut rest: Vec<(HPave, f64)> = Vec::with_capacity(list.len());
        for pv in list {
            rest.push((pv.clone(), vertex_and_parameter(pv)?.1));
        }
        while !rest.is_empty() {
            occt_parallel::tick();
            let mut parmin = f64::MAX;
            let mut found = None;
            for (i, (_, par)) in rest.iter().enumerate() {
                if *par < parmin {
                    parmin = *par;
                    found = Some(i);
                }
            }
            let i = found.ok_or(Error::Program("TopOpeBRepBuild_PaveSet::SortPave"))?;
            sorted_list.push(rest.remove(i).0);
        }

        let mut first_forward = sorted_list.len();
        for (i, pv) in sorted_list.iter().enumerate() {
            if vertex_and_parameter(pv)?.0.orientation() == Orientation::Forward {
                first_forward = i;
                break;
            }
        }
        sorted_list.rotate_left(first_forward);
        Ok(())
    }

    /// `Prepare`: puts the vertices of the edge before the others, unless one is there already, and sorts all.
    /// An INTERNAL vertex that is one of the edge takes the orientation it has in the edge; it is removed when it is
    /// EXTERNAL or oriented the other way round.
    pub fn prepare(&mut self) -> Result<()> {
        if self.prepare_done {
            return Ok(());
        }
        let is_ed = bt::degenerated(&self.edge);
        let mut edge_vertex_count = 0;
        if self.remove_pv {
            for ve in Explorer::find(&self.edge, ShapeEnum::Vertex) {
                let ve = topods::vertex(&ve)?;
                let ve_ori = ve.orientation();
                let ve_bound = matches!(ve_ori, Orientation::Forward | Orientation::Reversed);
                let mut add_ve = true;
                let mut add = false;
                // The vertices of the edge that were put at the head are skipped.
                for i in edge_vertex_count..self.vertices.len() {
                    let l = self.vertices[i].get();
                    let pave = l.as_pave().ok_or(Error::Program("TopOpeBRepBuild_PaveSet::Prepare"))?;
                    let vi_same_ve = pave.vertex().is_same(&ve);
                    let vsd_same_ve = pave.has_same_domain() && pave.same_domain().is_same(&ve);
                    if !(vi_same_ve || vsd_same_ve) || is_ed {
                        continue;
                    }
                    if ve_bound || vsd_same_ve {
                        match pave.vertex().orientation() {
                            Orientation::External => {
                                self.vertices.remove(i);
                            }
                            Orientation::Internal => self.vertices[i].change(|l| {
                                if let Some(p) = l.as_pave_mut() {
                                    p.change_vertex().set_orientation(ve_ori);
                                }
                            }),
                            vi_ori => {
                                if vi_ori != ve_ori {
                                    self.vertices.remove(i);
                                    if ve_bound && fun_islook(&self.edge)? {
                                        add = true;
                                    }
                                }
                            }
                        }
                    }
                    add_ve = add;
                    break;
                }
                if add_ve {
                    let par_ve = bt::parameter(&ve, &self.edge)?;
                    self.vertices.insert(0, Pave::new(&ve, par_ve, true));
                    edge_vertex_count += 1;
                }
            }
        }

        let ll = self.vertices.len();
        if ll == edge_vertex_count {
            // No vertices but those of the edge.
            self.vertices.clear();
        } else if ll >= 2 {
            let list = std::mem::take(&mut self.vertices);
            Self::sort_pave(&list, &mut self.vertices)?;
        }
        self.prepare_done = true;
        Ok(())
    }

    /// `HasEqualParameters`: are two different vertices at one parameter, or one at the start of the edge?
    pub fn has_equal_parameters(&mut self) -> Result<bool> {
        self.has_equal_parameters = false;
        let paves = self.vertices.iter().map(vertex_and_parameter).collect::<Result<Vec<_>>>()?;
        for (v1, p1) in &paves {
            for (v2, p2) in &paves {
                if !v2.is_equal(v1) && (p1 - p2).abs() < precision::p_confusion() {
                    self.has_equal_parameters = true;
                    self.equal_parameters = *p1;
                    return Ok(true);
                }
            }
        }
        if let (Some(_), _, f, _) = bt::curve(&self.edge) {
            if paves.iter().any(|(_, p1)| (p1 - f).abs() < precision::p_confusion()) {
                self.has_equal_parameters = true;
                self.equal_parameters = f;
            }
        }
        Ok(self.has_equal_parameters)
    }

    /// `ClosedVertices`: are the vertices with the lowest and the highest parameter the same?
    pub fn closed_vertices(&mut self) -> Result<bool> {
        if self.vertices.is_empty() {
            return Ok(false);
        }
        let (mut vmin, mut vmax) = (Shape::default(), Shape::default());
        let (mut parmin, mut parmax) = (f64::MAX, f64::MIN);
        for pv in &self.vertices {
            let (v, par) = vertex_and_parameter(pv)?;
            if par > parmax {
                vmax = v.clone();
                parmax = par;
            }
            if par < parmin {
                vmin = v;
                parmin = par;
            }
        }
        self.closed = vmin.is_same(&vmax);
        Ok(self.closed)
    }
}
