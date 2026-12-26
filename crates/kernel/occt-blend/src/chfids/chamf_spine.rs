// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_ChamfSpine.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};

use super::{ChFiDSSpine, ChamfMethod, ChamfMode};
use crate::error::{Error, Result};

/// The guideline of a chamfer, with its distances or angle.
#[derive(Clone)]
pub struct ChFiDSChamfSpine {
    spine: ChFiDSSpine,
    d1: f64,
    d2: f64,
    angle: f64,
    m_chamf: ChamfMethod,
    repaired: bool,
}

impl Default for ChFiDSChamfSpine {
    fn default() -> Self {
        Self::new()
    }
}

impl Deref for ChFiDSChamfSpine {
    type Target = ChFiDSSpine;
    fn deref(&self) -> &ChFiDSSpine {
        &self.spine
    }
}

impl DerefMut for ChFiDSChamfSpine {
    fn deref_mut(&mut self) -> &mut ChFiDSSpine {
        &mut self.spine
    }
}

impl ChFiDSChamfSpine {
    pub fn new() -> Self {
        let mut spine = ChFiDSSpine::new();
        spine.my_mode = ChamfMode::ClassicChamfer;
        Self { spine, d1: 0.0, d2: 0.0, angle: 0.0, m_chamf: ChamfMethod::Sym, repaired: false }
    }

    pub fn with_tol(tol: f64) -> Self {
        let mut spine = ChFiDSSpine::with_tol(tol);
        spine.my_mode = ChamfMode::ClassicChamfer;
        Self { spine, d1: 0.0, d2: 0.0, angle: 0.0, m_chamf: ChamfMethod::Sym, repaired: false }
    }

    pub fn get_dist(&self) -> Result<f64> {
        if self.m_chamf != ChamfMethod::Sym {
            return Err(Error::DomainError("Chamfer is not symmetric"));
        }
        Ok(self.d1)
    }

    pub fn set_dist(&mut self, dis: f64) {
        self.m_chamf = ChamfMethod::Sym;
        self.d1 = dis;
    }

    pub fn dists(&self) -> Result<(f64, f64)> {
        if self.m_chamf != ChamfMethod::TwoDist {
            return Err(Error::DomainError("Chamfer is not a Two Dists Chamfer"));
        }
        Ok((self.d1, self.d2))
    }

    pub fn set_dists(&mut self, dis1: f64, dis2: f64) {
        self.m_chamf = ChamfMethod::TwoDist;
        self.d1 = dis1;
        self.d2 = dis2;
    }

    pub fn get_dist_angle(&self) -> Result<(f64, f64)> {
        if self.m_chamf != ChamfMethod::DistAngle {
            return Err(Error::DomainError("Chamfer is not a Two Dists Chamfer"));
        }
        Ok((self.d1, self.angle))
    }

    pub fn set_dist_angle(&mut self, dis: f64, angle: f64) {
        self.m_chamf = ChamfMethod::DistAngle;
        self.d1 = dis;
        self.angle = angle;
    }

    pub fn set_mode(&mut self, mode: ChamfMode) {
        self.spine.my_mode = mode;
    }

    /// About how far the chamfer goes from its edge along the faces, where these stand at a right angle.
    pub fn reach(&self) -> f64 {
        let throat = if self.spine.my_mode == ChamfMode::ClassicChamfer { 1.0 } else { std::f64::consts::SQRT_2 };
        match self.m_chamf {
            ChamfMethod::Sym => throat * self.d1,
            ChamfMethod::TwoDist => throat * self.d1.max(self.d2),
            ChamfMethod::DistAngle => self.d1 * self.angle.tan().clamp(1.0, 10.0),
        }
    }

    /// Whether the faults of OCCT that DEPARTURES.md names are left out of the surfaces that `ChFiKPart` makes.
    pub fn repaired(&self) -> bool {
        self.repaired
    }

    pub fn repair(&mut self, on: bool) {
        self.repaired = on;
    }

    pub fn is_chamfer(&self) -> ChamfMethod {
        self.m_chamf
    }
}
