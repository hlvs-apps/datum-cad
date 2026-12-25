// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Curve.{hxx,cxx}`.

use occt_geom::geom2d::HCurve2d;
use occt_geom::HCurve;
use occt_gp::precision;
use occt_topo::Shape;

use super::HInterference;

/// A 3D curve with its tolerance, the two shapes it lies on and the interferences with them.
///
/// The C++ names its setters like its getters: here a setter starts with `set_`.
#[derive(Clone, Debug)]
pub struct Curve {
    curve: Option<HCurve>,
    first: f64,
    last: f64,
    range_defined: bool,
    tolerance: f64,
    is_walk: bool,
    s1: Shape,
    s2: Shape,
    sci1: Option<HInterference>,
    sci2: Option<HInterference>,
    keep: bool,
    mother: i32,
    ds_index: i32,
}

impl Default for Curve {
    /// `TopOpeBRepDS_Curve()`.
    fn default() -> Self {
        Self {
            curve: None,
            first: 0.0,
            last: 0.0,
            range_defined: false,
            tolerance: precision::confusion(),
            is_walk: false,
            s1: Shape::default(),
            s2: Shape::default(),
            sci1: None,
            sci2: None,
            keep: true,
            mother: 0,
            ds_index: 0,
        }
    }
}

impl Curve {
    /// `TopOpeBRepDS_Curve(P, T, IsWalk = false)`.
    pub fn new(c: Option<HCurve>, t: f64, is_walk: bool) -> Self {
        let mut r = Self::default();
        r.define_curve(c, t, is_walk);
        r
    }

    pub fn define_curve(&mut self, c: Option<HCurve>, t: f64, is_walk: bool) {
        self.curve = c;
        self.tolerance = t;
        self.is_walk = is_walk;
    }

    /// `Tolerance(tol)`.
    pub fn set_tolerance(&mut self, t: f64) {
        self.tolerance = t;
    }

    pub fn set_sci(&mut self, i1: Option<HInterference>, i2: Option<HInterference>) {
        self.sci1 = i1;
        self.sci2 = i2;
    }

    pub fn get_sci1(&self) -> Option<&HInterference> {
        self.sci1.as_ref()
    }

    pub fn get_sci2(&self) -> Option<&HInterference> {
        self.sci2.as_ref()
    }

    pub fn set_shapes(&mut self, s1: &Shape, s2: &Shape) {
        self.s1 = s1.clone();
        self.s2 = s2.clone();
    }

    /// `GetShapes(S1, S2)`.
    pub fn get_shapes(&self) -> (Shape, Shape) {
        (self.s1.clone(), self.s2.clone())
    }

    pub fn shape1(&self) -> &Shape {
        &self.s1
    }

    pub fn change_shape1(&mut self) -> &mut Shape {
        &mut self.s1
    }

    pub fn shape2(&self) -> &Shape {
        &self.s2
    }

    pub fn change_shape2(&mut self) -> &mut Shape {
        &mut self.s2
    }

    pub fn curve(&self) -> Option<&HCurve> {
        self.curve.as_ref()
    }

    pub fn set_range(&mut self, first: f64, last: f64) {
        self.first = first;
        self.last = last;
        self.range_defined = true;
    }

    /// `Range(First, Last)`: `None` when no range was set.
    pub fn range(&self) -> Option<(f64, f64)> {
        self.range_defined.then_some((self.first, self.last))
    }

    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    pub fn change_curve(&mut self) -> &mut Option<HCurve> {
        &mut self.curve
    }

    /// `Curve(C3D, Tol)`.
    pub fn set_curve(&mut self, c: Option<HCurve>, tol: f64) {
        self.curve = c;
        self.tolerance = tol;
    }

    /// `Curve1()`: the curve on the first surface.
    pub fn curve1(&self) -> Option<HCurve2d> {
        pcurve(self.sci1.as_ref())
    }

    /// `Curve1(PC1)`.
    pub fn set_curve1(&self, pc: Option<HCurve2d>) {
        set_pcurve(self.sci1.as_ref(), pc);
    }

    /// `Curve2()`: the curve on the second surface.
    pub fn curve2(&self) -> Option<HCurve2d> {
        pcurve(self.sci2.as_ref())
    }

    /// `Curve2(PC2)`.
    pub fn set_curve2(&self, pc: Option<HCurve2d>) {
        set_pcurve(self.sci2.as_ref(), pc);
    }

    pub fn is_walk(&self) -> bool {
        self.is_walk
    }

    pub fn change_is_walk(&mut self, b: bool) {
        self.is_walk = b;
    }

    pub fn keep(&self) -> bool {
        self.keep
    }

    pub fn change_keep(&mut self, b: bool) {
        self.keep = b;
    }

    pub fn mother(&self) -> i32 {
        self.mother
    }

    pub fn change_mother(&mut self, i: i32) {
        self.mother = i;
    }

    pub fn ds_index(&self) -> i32 {
        self.ds_index
    }

    pub fn change_ds_index(&mut self, i: i32) {
        self.ds_index = i;
    }
}

fn pcurve(sci: Option<&HInterference>) -> Option<HCurve2d> {
    sci.and_then(|i| i.get().as_surface_curve().and_then(|c| c.pcurve().cloned()))
}

fn set_pcurve(sci: Option<&HInterference>, pc: Option<HCurve2d>) {
    if let Some(i) = sci {
        i.change(|i| {
            if let Some(c) = i.as_surface_curve_mut() {
                c.set_pcurve(pc);
            }
        });
    }
}
