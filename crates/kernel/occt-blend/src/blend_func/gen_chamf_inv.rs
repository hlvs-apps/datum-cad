// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_GenChamfInv`. What the inverse functions of the chamfers have in common.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::precision;
use occt_math::Vector;

use crate::error::{Result, NULL};

/// What the inverse functions of the chamfers have in common.
pub struct BlendFuncGenChamfInv {
    pub(crate) surf1: SurfaceAdaptor,
    pub(crate) surf2: SurfaceAdaptor,
    pub(crate) curv: CurveAdaptor,
    pub(crate) csurf: Option<Curve2dAdaptor>,
    pub(crate) choix: i32,
    pub(crate) first: bool,
}

impl BlendFuncGenChamfInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: c.clone(),
            csurf: None,
            choix: 0,
            first: false,
        }
    }

    pub fn nb_equations(&self) -> i32 {
        4
    }

    pub fn set_curve(&mut self, on_first: bool, c: &Curve2dAdaptor) -> Result<()> {
        self.first = on_first;
        self.csurf = Some(c.clone());
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.csurf.as_ref().ok_or(NULL)?.resolution(tol);
        tolerance[2] = self.curv.resolution(tol)?;
        if self.first {
            tolerance[3] = self.surf2.u_resolution(tol)?;
            tolerance[4] = self.surf2.v_resolution(tol)?;
        } else {
            tolerance[3] = self.surf1.u_resolution(tol)?;
            tolerance[4] = self.surf1.v_resolution(tol)?;
        }
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.csurf.as_ref().ok_or(NULL)?.first_parameter();
        inf_bound[2] = self.curv.first_parameter();
        sup_bound[1] = self.csurf.as_ref().ok_or(NULL)?.last_parameter();
        sup_bound[2] = self.curv.last_parameter();
        if self.first {
            inf_bound[3] = self.surf2.first_u_parameter();
            inf_bound[4] = self.surf2.first_v_parameter();
            sup_bound[3] = self.surf2.last_u_parameter();
            sup_bound[4] = self.surf2.last_v_parameter();
            if !precision::is_infinite(inf_bound[3]) && !precision::is_infinite(sup_bound[3]) {
                let range = sup_bound[3] - inf_bound[3];
                inf_bound[3] -= range;
                sup_bound[3] += range;
            }
            if !precision::is_infinite(inf_bound[4]) && !precision::is_infinite(sup_bound[4]) {
                let range = sup_bound[4] - inf_bound[4];
                inf_bound[4] -= range;
                sup_bound[4] += range;
            }
        } else {
            inf_bound[3] = self.surf1.first_u_parameter();
            inf_bound[4] = self.surf1.first_v_parameter();
            sup_bound[3] = self.surf1.last_u_parameter();
            sup_bound[4] = self.surf1.last_v_parameter();
            if !precision::is_infinite(inf_bound[3]) && !precision::is_infinite(sup_bound[3]) {
                let range = sup_bound[3] - inf_bound[3];
                inf_bound[3] -= range;
                sup_bound[3] += range;
            }
            if !precision::is_infinite(inf_bound[4]) && !precision::is_infinite(sup_bound[4]) {
                let range = sup_bound[4] - inf_bound[4];
                inf_bound[4] -= range;
                sup_bound[4] += range;
            }
        }
        Ok(())
    }
}
