// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_BuildEdges.cxx`.

use std::rc::Rc;

use occt_topo::{topods, Shape, ShapeEnum, State};

use crate::build::{Builder, EdgeBuilder, Loops, PaveClassifier, PaveSet};
use crate::ds::{CurveExplorer, HDataStructure, Kind, ListOfInterference};
use crate::error::{Error, Result};

impl Builder {
    /// `BuildEdges(iC, HDS)`: the edges between the points on a curve. Edges that got another curve, because this one
    /// was approximated anew, belong to that one, and this curve is removed.
    pub fn build_edges_of_curve(&mut self, i_c: i32, hds: &Rc<HDataStructure>) -> Result<()> {
        let mut c = hds.curve(i_c);
        if c.curve().is_none() && c.get_sci1().is_none() && c.get_sci2().is_none() {
            return Ok(());
        }
        let mut an_edge = Shape::default();
        self.build_tool.make_edge_in_ds(&mut an_edge, &c, hds.ds())?;
        let mut pvs = PaveSet::new(&an_edge)?;
        self.fill_vertex_set(&mut hds.curve_points(i_c), State::In, &mut pvs)?;
        let mut vcl = PaveClassifier::new(&an_edge)?;
        if pvs.has_equal_parameters()? {
            vcl.set_first_parameter(pvs.equal_parameters());
        }
        vcl.closed_vertices(pvs.closed_vertices()?);
        pvs.init_loop()?;
        if !pvs.more_loop() {
            return Ok(());
        }
        let mut edbu = EdgeBuilder::from_pave_set(&mut pvs, &mut vcl, false)?;
        let mut el = std::mem::take(self.change_new_edges(i_c));
        self.make_edges(&an_edge, &mut edbu, &mut el)?;
        let old_edge = topods::edge(&an_edge)?;
        let mut inew_c = -1;
        for new_edge in &mut el {
            let mut e = topods::edge(new_edge)?;
            self.build_tool.recompute_curves(&mut c, &old_edge, &mut e, &mut inew_c, hds)?;
            *new_edge = e.into_shape();
            if inew_c != -1 {
                self.change_new_edges(inew_c).push(new_edge.clone());
            }
        }
        if inew_c != -1 {
            hds.remove_curve(i_c);
        } else {
            for new_edge in &mut el {
                self.build_tool.update_edge(&an_edge, new_edge)?;
            }
        }
        *self.change_new_edges(i_c) = el;
        Ok(())
    }

    /// `BuildEdges(HDS)`: the edges of all curves; then the points that nothing uses are removed.
    pub fn build_edges(&mut self, hds: &Rc<HDataStructure>) -> Result<()> {
        let bds = hds.ds();
        self.new_edges.clear();

        // The curves from the first daughter on are of an earlier call.
        let mut ick = 0;
        let mut cex = CurveExplorer::new(bds, false)?;
        while cex.more() {
            occt_parallel::tick();
            let ic = cex.index();
            if cex.is_curve_keep(ic)? && cex.curve_at(ic)?.mother() != 0 {
                ick = ic;
                break;
            }
            cex.next()?;
        }
        if ick != 0 {
            cex.init(bds, true)?;
            while cex.more() {
                occt_parallel::tick();
                bds.remove_curve(cex.index());
                cex.next()?;
            }
            bds.change_nb_curves(ick - 1);
        }

        cex.init(bds, false)?;
        while cex.more() {
            occt_parallel::tick();
            let ic = cex.index();
            if cex.curve_at(ic)?.mother() == 0 {
                self.build_edges_of_curve(ic, hds)?;
            }
            cex.next()?;
        }

        let np = hds.nb_points();
        let mut used = vec![false; usize::try_from(np).unwrap_or(0) + 1];
        let mut mark = |l: ListOfInterference, only_known: bool| -> Result<()> {
            for i in &l {
                let i = i.get();
                let geometry = (i.geometry_type() == Kind::Point && (!only_known || i.geometry() <= np))
                    .then(|| i.geometry());
                let support = (i.support_type() == Kind::Point).then(|| i.support());
                for ip in geometry.into_iter().chain(support) {
                    let place = usize::try_from(ip).ok().and_then(|ip| used.get_mut(ip));
                    *place.ok_or(Error::OutOfRange("TopOpeBRepBuild_Builder::BuildEdges"))? = true;
                }
            }
            Ok(())
        };
        cex.init(bds, true)?;
        while cex.more() {
            occt_parallel::tick();
            mark(bds.curve_interferences(cex.index()), true)?;
            cex.next()?;
        }
        for is in 1..=bds.nb_shapes() {
            let s = bds.shape(is, true);
            if !s.is_null() && s.shape_type() == ShapeEnum::Edge {
                mark(bds.shape_interferences(is, true)?, false)?;
            }
        }
        for ip in 1..=np {
            if !used[ip as usize] {
                bds.remove_point(ip)?;
            }
        }
        Ok(())
    }
}
