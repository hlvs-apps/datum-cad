// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_Stripe.{hxx,lxx,cxx}`.

use occt_geom::geom2d::HCurve2d;
use occt_topo::Orientation;

use super::{HSpine, HSurfData};
use crate::error::{Error, Result};

/// A contour that is being rounded or chamfered: its guideline, its surfaces, and what is in the data structure of its
/// two ends.
#[derive(Clone)]
pub struct ChFiDSStripe {
    pardeb1: f64,
    parfin1: f64,
    pardeb2: f64,
    parfin2: f64,
    my_spine: Option<HSpine>,
    my_hdata: Option<Vec<HSurfData>>,
    pcrv1: Option<HCurve2d>,
    pcrv2: Option<HCurve2d>,
    my_choix: i32,
    index_of_solid: i32,
    index_of_curve1: i32,
    index_of_curve2: i32,
    index_first_p_on_s1: i32,
    index_last_p_on_s1: i32,
    index_first_p_on_s2: i32,
    index_last_p_on_s2: i32,
    beg_filled: i32,
    end_filled: i32,
    my_or1: Orientation,
    my_or2: Orientation,
    orcurv1: Orientation,
    orcurv2: Orientation,
}

impl Default for ChFiDSStripe {
    fn default() -> Self {
        Self::new()
    }
}

impl ChFiDSStripe {
    pub fn new() -> Self {
        Self {
            pardeb1: 0.0,
            parfin1: 0.0,
            pardeb2: 0.0,
            parfin2: 0.0,
            my_spine: None,
            my_hdata: None,
            pcrv1: None,
            pcrv2: None,
            my_choix: 0,
            index_of_solid: 0,
            index_of_curve1: 0,
            index_of_curve2: 0,
            index_first_p_on_s1: 0,
            index_last_p_on_s1: 0,
            index_first_p_on_s2: 0,
            index_last_p_on_s2: 0,
            beg_filled: 0,
            end_filled: 0,
            my_or1: Orientation::Forward,
            my_or2: Orientation::Forward,
            orcurv1: Orientation::Forward,
            orcurv2: Orientation::Forward,
        }
    }

    /// `Reset()`: the C++ nullifies the first curve twice and keeps the second.
    pub fn reset(&mut self) -> Result<()> {
        self.my_hdata = None;
        self.orcurv1 = Orientation::Forward;
        self.orcurv2 = Orientation::Forward;
        self.pcrv1 = None;
        match &self.my_spine {
            Some(sp) => sp.change(|s| s.reset(false)),
            None => Err(Error::NullObject("ChFiDS_Stripe::Reset: no spine")),
        }
    }

    /// `SetOfSurfData()`: empty as long as the C++ has a null handle, see `has_set_of_surf_data`.
    pub fn set_of_surf_data(&self) -> &[HSurfData] {
        self.my_hdata.as_deref().unwrap_or(&[])
    }

    /// `!SetOfSurfData().IsNull()`.
    pub fn has_set_of_surf_data(&self) -> bool {
        self.my_hdata.is_some()
    }

    /// `ChangeSetOfSurfData()->ChangeSequence()`; a set that is not there is made.
    pub fn change_set_of_surf_data(&mut self) -> &mut Vec<HSurfData> {
        self.my_hdata.get_or_insert_with(Vec::new)
    }

    pub fn spine(&self) -> Option<&HSpine> {
        self.my_spine.as_ref()
    }

    /// `ChangeSpine() = S`.
    pub fn set_spine(&mut self, s: HSpine) {
        self.my_spine = Some(s);
    }

    pub fn choix(&self) -> i32 {
        self.my_choix
    }
    pub fn set_choix(&mut self, c: i32) {
        self.my_choix = c;
    }

    /// `Parameters(First, Pdeb, Pfin)`, also `FirstParameters` and `LastParameters`.
    pub fn parameters(&self, first: bool) -> (f64, f64) {
        if first {
            (self.pardeb1, self.parfin1)
        } else {
            (self.pardeb2, self.parfin2)
        }
    }

    pub fn set_parameters(&mut self, first: bool, pdeb: f64, pfin: f64) {
        if first {
            self.pardeb1 = pdeb;
            self.parfin1 = pfin;
        } else {
            self.pardeb2 = pdeb;
            self.parfin2 = pfin;
        }
    }

    /// `Curve(First)`, also `FirstCurve()` and `LastCurve()`.
    pub fn curve(&self, first: bool) -> i32 {
        if first {
            self.index_of_curve1
        } else {
            self.index_of_curve2
        }
    }

    pub fn set_curve(&mut self, index: i32, first: bool) {
        if first {
            self.index_of_curve1 = index;
        } else {
            self.index_of_curve2 = index;
        }
    }

    /// `PCurve(First)`, also `FirstPCurve()` and `LastPCurve()`.
    pub fn p_curve(&self, first: bool) -> Option<&HCurve2d> {
        if first {
            self.pcrv1.as_ref()
        } else {
            self.pcrv2.as_ref()
        }
    }

    pub fn change_p_curve(&mut self, first: bool) -> &mut Option<HCurve2d> {
        if first {
            &mut self.pcrv1
        } else {
            &mut self.pcrv2
        }
    }

    /// `Orientation(OnS)`, also `OrientationOnFace1()` and `OrientationOnFace2()`.
    pub fn orientation_on_s(&self, on_s: i32) -> Orientation {
        if on_s == 1 {
            self.my_or1
        } else {
            self.my_or2
        }
    }

    pub fn set_orientation_on_s(&mut self, or: Orientation, on_s: i32) {
        if on_s == 1 {
            self.my_or1 = or;
        } else {
            self.my_or2 = or;
        }
    }

    /// `Orientation(First)`, also `FirstPCurveOrientation()` and `LastPCurveOrientation()`.
    pub fn orientation_curve(&self, first: bool) -> Orientation {
        if first {
            self.orcurv1
        } else {
            self.orcurv2
        }
    }

    pub fn set_orientation_curve(&mut self, or: Orientation, first: bool) {
        if first {
            self.orcurv1 = or;
        } else {
            self.orcurv2 = or;
        }
    }

    /// `IndexPoint(First, OnS)`, also `IndexFirstPointOnS1()` and the others.
    pub fn index_point(&self, first: bool, on_s: i32) -> i32 {
        match (first, on_s) {
            (true, 1) => self.index_first_p_on_s1,
            (true, _) => self.index_first_p_on_s2,
            (false, 1) => self.index_last_p_on_s1,
            (false, _) => self.index_last_p_on_s2,
        }
    }

    pub fn set_index_point(&mut self, index: i32, first: bool, on_s: i32) {
        match (first, on_s) {
            (true, 1) => self.index_first_p_on_s1 = index,
            (true, _) => self.index_first_p_on_s2 = index,
            (false, 1) => self.index_last_p_on_s1 = index,
            (false, _) => self.index_last_p_on_s2 = index,
        }
    }

    pub fn solid_index(&self) -> i32 {
        self.index_of_solid
    }
    pub fn set_solid_index(&mut self, index: i32) {
        self.index_of_solid = index;
    }

    /// `InDS(First, Nb = 1)`.
    pub fn in_ds(&mut self, first: bool, nb: i32) {
        if first {
            self.beg_filled = nb;
        } else {
            self.end_filled = nb;
        }
    }

    pub fn is_in_ds(&self, first: bool) -> i32 {
        if first {
            self.beg_filled
        } else {
            self.end_filled
        }
    }
}
