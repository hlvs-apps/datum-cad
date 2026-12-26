// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_GapTool.{hxx,cxx}`.

use std::collections::{BTreeMap, HashMap};
use std::rc::Rc;

use occt_topo::{Shape, ShapeEnum};

use crate::ds::{Curve, HDataStructure, HInterference, Kind};
use crate::error::{Error, Result};

/// Finds the interferences at a point, and the edge and faces they belong to, for the `GapFiller`.
#[derive(Clone, Debug)]
pub struct GapTool {
    hds: Rc<HDataStructure>,
    g_to_i: BTreeMap<i32, Vec<HInterference>>,
    /// Keyed by the object, which its entry keeps alive.
    inter_to_shape: HashMap<usize, (HInterference, Shape)>,
}

impl GapTool {
    /// `TopOpeBRepDS_GapTool(HDS)`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        let mut r = Self { hds: Rc::clone(hds), g_to_i: BTreeMap::new(), inter_to_shape: HashMap::new() };
        r.init(hds);
        r
    }

    /// `StoreGToI`.
    fn store_g_to_i(&mut self, i: &HInterference) {
        self.g_to_i.entry(i.get().geometry()).or_default().push(i.clone());
    }

    /// `Init`, TopOpeBRepDS_GapTool.cxx line 52: adds the interferences at points. What is there stays, as in the C++.
    pub fn init(&mut self, hds: &Rc<HDataStructure>) {
        self.hds = Rc::clone(hds);
        let at_point = |i: &HInterference| i.get().geometry_type() == Kind::Point;
        for n in 1..=hds.nb_shapes() {
            let s = hds.shape(n, true);
            for i in hds.ds().shape_interferences_of(&s, true).iter().filter(|i| at_point(i)) {
                self.inter_to_shape.insert(i.id(), (i.clone(), s.clone()));
                self.store_g_to_i(i);
            }
        }
        for n in 1..=hds.nb_curves() {
            for i in hds.ds().curve_interferences(n).iter().filter(|i| at_point(i)) {
                self.store_g_to_i(i);
            }
        }
    }

    /// `Curve(I, C)`, TopOpeBRepDS_GapTool.cxx line 89: the curve whose point this is.
    pub fn curve(&self, i: &HInterference) -> Result<Option<Curve>> {
        let (gk, g, sk, s) = i.get().gkgsks();
        if gk != Kind::Point {
            return Ok(None);
        }
        if sk == Kind::Curve {
            return Ok(Some(self.hds.curve(s)));
        }
        let on_curve = self.interferences(g)?.iter().map(|i| i.get().gkgsks()).find(|&(_, _, sk, _)| sk == Kind::Curve);
        Ok(on_curve.map(|(_, _, _, s)| self.hds.curve(s)))
    }

    /// `Interferences(IP)`: those at a point; an error when there are none.
    pub fn interferences(&self, ip: i32) -> Result<&[HInterference]> {
        self.g_to_i.get(&ip).map(Vec::as_slice).ok_or(Error::NoSuchObject("TopOpeBRepDS_GapTool::Interferences"))
    }

    /// `SameInterferences(I)`: those at the same point.
    pub fn same_interferences(&self, i: &HInterference) -> Result<&[HInterference]> {
        self.interferences(i.get().geometry())
    }

    /// `ChangeSameInterferences(I)`.
    pub fn change_same_interferences(&mut self, i: &HInterference) -> Result<&mut Vec<HInterference>> {
        self.g_to_i
            .get_mut(&i.get().geometry())
            .ok_or(Error::NoSuchObject("TopOpeBRepDS_GapTool::ChangeSameInterferences"))
    }

    /// The shape that holds an interference.
    fn shape_of(&self, i: &HInterference) -> Option<&Shape> {
        self.inter_to_shape.get(&i.id()).map(|(_, s)| s)
    }

    /// `EdgeSupport(I, E)`, TopOpeBRepDS_GapTool.cxx line 144: the edge the point is on.
    pub fn edge_support(&self, i: &HInterference) -> Result<Option<Shape>> {
        if i.get().geometry_type() != Kind::Point {
            return Ok(None);
        }
        let edge_of = |i: &HInterference| self.shape_of(i).filter(|s| s.shape_type() == ShapeEnum::Edge).cloned();
        if let Some(e) = edge_of(i) {
            return Ok(Some(e));
        }
        Ok(self.same_interferences(i)?.iter().find_map(edge_of))
    }

    /// `FacesSupport(I, F1, F2)`, TopOpeBRepDS_GapTool.cxx line 179: the faces whose section the point comes from.
    pub fn faces_support(&self, i: &HInterference) -> Result<Option<(Shape, Shape)>> {
        Ok(self.curve(i)?.map(|c| c.get_shapes()))
    }

    /// The parameter of an interference that lies on the edge `e`.
    fn parameter_on(&self, i: &HInterference, e: &Shape) -> Result<Option<f64>> {
        if !self.shape_of(i).is_some_and(|s| s.is_same(e)) {
            return Ok(None);
        }
        let i = i.get();
        let c = i.as_curve_point().ok_or(Error::NullObject("TopOpeBRepDS_GapTool::ParameterOnEdge"))?;
        Ok(Some(c.parameter()))
    }

    /// `ParameterOnEdge(I, E, U)`, TopOpeBRepDS_GapTool.cxx line 194.
    pub fn parameter_on_edge(&self, i: &HInterference, e: &Shape) -> Result<Option<f64>> {
        if i.get().geometry_type() != Kind::Point {
            return Ok(None);
        }
        if let Some(u) = self.parameter_on(i, e)? {
            return Ok(Some(u));
        }
        for ii in self.same_interferences(i)? {
            if let Some(u) = self.parameter_on(ii, e)? {
                return Ok(Some(u));
            }
        }
        Ok(None)
    }

    /// `SetParameterOnEdge(I, E, U)`, TopOpeBRepDS_GapTool.cxx line 230: for all interferences at the point on the edge.
    pub fn set_parameter_on_edge(&self, i: &HInterference, e: &Shape, u: f64) -> Result<()> {
        if i.get().geometry_type() != Kind::Point {
            return Ok(());
        }
        for ii in std::iter::once(i).chain(self.same_interferences(i)?) {
            if self.shape_of(ii).is_some_and(|s| s.is_same(e)) {
                ii.change(|x| x.as_curve_point_mut().map(|c| c.set_parameter(u)))
                    .ok_or(Error::NullObject("TopOpeBRepDS_GapTool::SetParameterOnEdge"))?;
            }
        }
        Ok(())
    }

    /// `SetPoint(I, IP)`, TopOpeBRepDS_GapTool.cxx line 263: all interferences at the point of `i` go to the point `ip`.
    pub fn set_point(&mut self, i: &HInterference, ip: i32) -> Result<()> {
        if ip != i.get().geometry() {
            for ii in self.same_interferences(i)?.to_vec() {
                ii.change(|x| x.set_geometry(ip));
                self.store_g_to_i(&ii);
            }
        }
        Ok(())
    }
}
