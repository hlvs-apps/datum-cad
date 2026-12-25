// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `HatchGen` and `Geom2dHatch` of `TKGeomAlgo`: the pieces of a line that lie inside a contour of curves. Only
//! `ChFi3d_Builder::SplitKPart` uses them here. `HatchGen` is ported but for `PointOnElement` from an intersection and
//! the merging of points; of `Geom2dHatch_Hatcher` the functions that `SplitKPart` calls are declared, and
//! `Geom2dHatch_Intersector`, `_Element`, `_Elements`, `_Hatching`, `_Classifier` are up to its port.

// For the functions that are not ported yet.
#![allow(dead_code, unused_variables)]

use occt_geom::Geom2dAdaptorCurve;
use occt_topo::{Orientation, State};

use crate::error::{Error, Result};

/// `HatchGen_ErrorStatus`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorStatus {
    NoProblem,
    TrimFailure,
    TransitionFailure,
    IncoherentParity,
    IncompatibleStates,
}

/// `HatchGen_IntersectionType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntersectionType {
    True,
    Touch,
    Tangent,
    Undetermined,
}

/// `HatchGen_IntersectionPoint`, the members that both kinds of points have.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IntersectionPoint {
    pub index: i32,
    pub parameter: f64,
    pub position: Orientation,
    pub state_before: State,
    pub state_after: State,
    pub segment_beginning: bool,
    pub segment_end: bool,
}

impl Default for IntersectionPoint {
    /// `HatchGen_IntersectionPoint()`.
    fn default() -> Self {
        Self {
            index: 0,
            parameter: f64::MAX,
            position: Orientation::Internal,
            state_before: State::Unknown,
            state_after: State::Unknown,
            segment_beginning: false,
            segment_end: false,
        }
    }
}

/// `HatchGen_PointOnElement`: a crossing seen from the element.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointOnElement {
    pub base: IntersectionPoint,
    pub intersection_type: IntersectionType,
}

impl Default for PointOnElement {
    /// `HatchGen_PointOnElement()`.
    fn default() -> Self {
        Self { base: IntersectionPoint::default(), intersection_type: IntersectionType::Undetermined }
    }
}

/// `HatchGen_PointOnHatching`: a crossing seen from the hatching, with all elements that meet there.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PointOnHatching {
    pub base: IntersectionPoint,
    pub points: Vec<PointOnElement>,
}

impl PointOnHatching {
    /// `Parameter()`.
    pub fn parameter(&self) -> f64 {
        self.base.parameter
    }

    /// `NbPoints()`.
    pub fn nb_points(&self) -> i32 {
        self.points.len() as i32
    }

    /// `Point(Index)`, from 1.
    pub fn point(&self, index: i32) -> Result<&PointOnElement> {
        let i = usize::try_from(index).ok().and_then(|i| i.checked_sub(1));
        i.and_then(|i| self.points.get(i)).ok_or(Error::OutOfRange("HatchGen_PointOnHatching::Point"))
    }
}

/// `HatchGen_Domain`: a piece of a hatching, open at an end without a point.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Domain {
    pub first_point: Option<PointOnHatching>,
    pub second_point: Option<PointOnHatching>,
}

/// `Geom2dHatch_Hatcher`.
#[derive(Clone, Debug)]
pub struct Hatcher {
    /// `Confusion2d` of the `Geom2dHatch_Intersector` that the C++ takes, and its `Tangency`.
    intersector_tolerances: (f64, f64),
    confusion2d: f64,
    confusion3d: f64,
    elements: Vec<(Geom2dAdaptorCurve, Orientation)>,
    hatchings: Vec<Geom2dAdaptorCurve>,
}

impl Hatcher {
    /// `Geom2dHatch_Hatcher(Geom2dHatch_Intersector(Confusion, Tangency), Confusion2d, Confusion3d, KeepPnt = false,
    /// KeepSeg = false)`.
    pub fn new(confusion: f64, tangency: f64, confusion2d: f64, confusion3d: f64) -> Self {
        Self {
            intersector_tolerances: (confusion, tangency),
            confusion2d,
            confusion3d,
            elements: Vec::new(),
            hatchings: Vec::new(),
        }
    }

    /// `Geom2dHatch_Hatcher::AddElement(Curve, Orientation)`.
    pub fn add_element(&mut self, curve: &Geom2dAdaptorCurve, orientation: Orientation) -> Result<i32> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::AddElement"))
    }

    /// `Geom2dHatch_Hatcher::HatchingCurve(IndH)`.
    pub fn hatching_curve(&self, ind_h: i32) -> Result<&Geom2dAdaptorCurve> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::HatchingCurve"))
    }

    /// `Geom2dHatch_Hatcher::Trim(Curve)`: adds a hatching, cuts it, and gives its index.
    pub fn trim(&mut self, curve: &Geom2dAdaptorCurve) -> Result<i32> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::Trim"))
    }

    /// `Geom2dHatch_Hatcher::ComputeDomains(IndH)`.
    pub fn compute_domains(&mut self, ind_h: i32) -> Result<()> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::ComputeDomains"))
    }

    /// `Geom2dHatch_Hatcher::IsDone(IndH)`.
    pub fn is_done(&self, ind_h: i32) -> Result<bool> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::IsDone"))
    }

    /// `Geom2dHatch_Hatcher::NbDomains(IndH)`.
    pub fn nb_domains(&self, ind_h: i32) -> Result<i32> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::NbDomains"))
    }

    /// `Geom2dHatch_Hatcher::Domain(IndH, IDom)`, both from 1.
    pub fn domain(&self, ind_h: i32, i_dom: i32) -> Result<&Domain> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::Domain"))
    }

    /// The same domain to change: `Tri` writes through a cast from `const`.
    pub fn change_domain(&mut self, ind_h: i32, i_dom: i32) -> Result<&mut Domain> {
        Err(Error::NotImplemented("Geom2dHatch_Hatcher::Domain"))
    }
}
