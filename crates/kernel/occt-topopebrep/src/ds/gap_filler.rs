// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_GapFiller.{hxx,cxx}`. `CheckConnexity` and `AddPointsOnConnexShape` do nothing in the C++ and are left
//! out.

use std::collections::BTreeSet;
use std::rc::Rc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_gp::precision;
use occt_topo::{topods, Explorer, Shape};

use super::association::Association;
use super::gap_tool::GapTool;
use crate::ds::{fdscnx_edge_connexity_same_shape, HDataStructure, HInterference, Kind, Point};
use crate::error::Result;

/// Closes gaps between sections: end points on the same edge that belong together become one.
#[derive(Clone, Debug)]
pub struct GapFiller {
    hds: Rc<HDataStructure>,
    gap_tool: GapTool,
    asso: Association,
}

/// `Contains(F, E)`, TopOpeBRepDS_GapFiller.cxx line 88.
fn contains(f: &Shape, e: &Shape) -> bool {
    let mut exp = Explorer::find(f, e.shape_type());
    while exp.more() {
        occt_parallel::tick();
        if exp.current().is_same(e) {
            return true;
        }
        exp.next();
    }
    false
}

impl GapFiller {
    /// `TopOpeBRepDS_GapFiller(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self { hds: Rc::clone(hds), gap_tool: GapTool::new(hds), asso: Association::new() }
    }

    /// `Perform`, TopOpeBRepDS_GapFiller.cxx line 53.
    pub fn perform(&mut self) -> Result<()> {
        self.gap_tool.init(&self.hds);
        let mut view = BTreeSet::new();
        // Pairs
        for n in 1..=self.hds.nb_curves() {
            for i in self.hds.ds().curve_interferences(n) {
                let (gk, g, _, _) = i.get().gkgsks();
                if gk == Kind::Point && view.insert(g) {
                    let mut ali = Vec::new();
                    self.find_associated_points(&i, &mut ali)?;
                    self.asso.associate_list(&i, &ali);
                }
            }
        }
        // The geometries change
        self.build_new_geometries()
    }

    /// `FindAssociatedPoints`, TopOpeBRepDS_GapFiller.cxx line 104: the points that are where the point of `i` is.
    pub fn find_associated_points(&self, i: &HInterference, li: &mut Vec<HInterference>) -> Result<()> {
        if self.gap_tool.same_interferences(i)?.iter().any(|x| self.asso.has_association(x)) {
            return Ok(());
        }

        // Looked for among the points that are
        // - on the same edge
        // - on the other face at the edge
        // - in the same cutting face.

        // LI = { the interferences on the edge }
        let Some(e) = self.gap_tool.edge_support(i)? else {
            return Ok(());
        };
        self.add_points_on_shape(&e, li);

        let Some((mut f1, mut f2)) = self.gap_tool.faces_support(i)? else {
            li.clear();
            return Ok(());
        };
        if !contains(&f1, &e) {
            std::mem::swap(&mut f1, &mut f2);
        }

        let lf: Vec<Shape> =
            fdscnx_edge_connexity_same_shape(&e, &self.hds)?.into_iter().filter(|f| !f.is_same(&f1)).collect();
        // If the point of I is on two faces at E, the sections are connected: there is nothing to associate.
        for f in &lf {
            if self.is_on_face(i, f)? {
                li.clear();
                return Ok(());
            }
        }

        // LI = { the interferences on the edge && on another section in the other face at E }
        for f in &lf {
            self.filter_by_face(f, li)?;
        }
        // LI = LI && point in the same face Support2
        if !li.is_empty() {
            self.filter_by_face(&f2, li)?;
        }

        // Selection by distance
        if !li.is_empty() {
            self.filter_by_incident_distance(&f2, i, li)?;
        }

        if !li.is_empty() {
            li.push(i.clone());
        }
        Ok(())
    }

    /// `AddPointsOnShape`, TopOpeBRepDS_GapFiller.cxx line 214.
    pub fn add_points_on_shape(&self, s: &Shape, li: &mut Vec<HInterference>) {
        li.extend(self.hds.ds().shape_interferences_of(s, true));
    }

    /// `FilterByFace`, TopOpeBRepDS_GapFiller.cxx line 239: only the interferences computed on the face stay.
    pub fn filter_by_face(&self, f: &Shape, li: &mut Vec<HInterference>) -> Result<()> {
        let mut it = 0;
        while let Some(i) = li.get(it) {
            occt_parallel::tick();
            if self.is_on_face(i, f)? {
                it += 1;
            } else {
                li.remove(it);
            }
        }
        Ok(())
    }

    /// `IsOnFace`, TopOpeBRepDS_GapFiller.cxx line 263: does the interference come from an intersection with the face?
    pub fn is_on_face(&self, i: &HInterference, f: &Shape) -> Result<bool> {
        Ok(self.gap_tool.curve(i)?.is_some_and(|c| c.shape1().is_same(f) || c.shape2().is_same(f)))
    }

    /// `FilterByEdge`, TopOpeBRepDS_GapFiller.cxx line 285: only the interferences with the support `e` stay.
    pub fn filter_by_edge(&self, e: &Shape, li: &mut Vec<HInterference>) -> Result<()> {
        let mut it = 0;
        while let Some(i) = li.get(it) {
            occt_parallel::tick();
            if self.is_on_edge(i, e)? {
                it += 1;
            } else {
                li.remove(it);
            }
        }
        Ok(())
    }

    /// `IsOnEdge`, TopOpeBRepDS_GapFiller.cxx line 307: has one of the interferences at the point the support `e`?
    pub fn is_on_edge(&self, i: &HInterference, e: &Shape) -> Result<bool> {
        Ok(self.gap_tool.same_interferences(i)?.iter().any(|ic| {
            let ic = ic.get();
            ic.support_type() == Kind::Edge && self.hds.shape(ic.support(), true).is_same(e)
        }))
    }

    /// `FilterByIncidentDistance`, TopOpeBRepDS_GapFiller.cxx line 399: only the nearest point stays, and none that is
    /// farther away than 20 times the tolerance.
    ///
    /// The C++ also compares the normals of the face `f` at the points (its static function `Normal`), but rejects a
    /// point that is too far away whatever they are.
    pub fn filter_by_incident_distance(
        &self,
        f: &Shape,
        i: &HInterference,
        li: &mut Vec<HInterference>,
    ) -> Result<()> {
        let _ = f;
        let mut dist_min = precision::infinite();
        let mut i_sol = None;

        let pi1 = self.hds.point(i.get().geometry())?;
        let gpi = *pi1.point();
        let tol_dist = 20.0 * pi1.tolerance();

        for ci in li.iter() {
            if ci.get().has_same_geometry(&i.get()) {
                continue;
            }
            let dist = self.hds.point(ci.get().geometry())?.point().distance(&gpi);
            if !(dist > tol_dist) && dist < dist_min {
                dist_min = dist;
                i_sol = Some(ci.clone());
            }
        }

        li.clear();
        li.extend(i_sol);
        Ok(())
    }

    /// `ReBuildGeom`, TopOpeBRepDS_GapFiller.cxx line 466: one point in the middle for all that belong together.
    fn rebuild_geom(&mut self, i: &HInterference, view: &mut BTreeSet<i32>) -> Result<()> {
        if !self.asso.has_association(i) {
            return Ok(());
        }
        let li = self.asso.associated(i).to_vec();

        let mut tol_max = 0.0_f64;
        let mut u_min = precision::infinite();
        let mut u_max = -u_min;
        let e = self.gap_tool.edge_support(i)?.unwrap_or_default();
        let mut ce = Shape::default();

        // The new point
        for k in &li {
            tol_max = tol_max.max(self.hds.point(k.get().geometry())?.tolerance());
            if let Some(u) = self.gap_tool.parameter_on_edge(k, &e)? {
                u_min = u_min.min(u);
                u_max = u_max.max(u);
            }
            if let Some(s) = self.gap_tool.edge_support(k)? {
                ce = s;
            }
            if !ce.is_same(&e) {
                return Ok(());
            }
        }
        let u = (u_max + u_min) * 0.5;
        let gp = BRepAdaptorCurve::new(&topods::edge(&e)?)?.d0(u)?;

        // Update
        let ip = self.hds.ds().add_point(&Point::new(gp, tol_max));
        for k in &li {
            view.insert(k.get().geometry());
            self.gap_tool.set_parameter_on_edge(k, &e, u)?;
            self.gap_tool.set_point(k, ip)?;
        }
        self.gap_tool.set_parameter_on_edge(i, &e, u)?;
        self.gap_tool.set_point(i, ip)?;
        view.insert(ip);
        Ok(())
    }

    /// `BuildNewGeometries`, TopOpeBRepDS_GapFiller.cxx line 518.
    pub fn build_new_geometries(&mut self) -> Result<()> {
        let mut view = BTreeSet::new();
        let nb_points = self.hds.nb_points();
        for n in 1..=self.hds.nb_curves() {
            for i in self.hds.ds().curve_interferences(n) {
                let ip = i.get().geometry();
                if view.insert(ip) && ip <= nb_points {
                    self.rebuild_geom(&i, &mut view)?;
                }
            }
        }
        Ok(())
    }
}
