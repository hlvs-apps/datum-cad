// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_CurvPointRadInv`. Finds the section of a rolling ball that goes through a point and touches a curve.

use occt_blend::error::{Error, Result};
use occt_blend::linear::linear1_plus;
use occt_brepadaptor::CurveAdaptor;
use occt_gp::Pnt;
use occt_math::{Matrix, Vector};

/// Finds the section of a rolling ball that goes through a point and touches a curve.
pub struct CurvPointRadInv {
    curv1: CurveAdaptor,
    curv2: CurveAdaptor,
    point: Pnt,
    choix: i32,
    error: Option<Error>,
}

impl CurvPointRadInv {
    pub fn new(c1: CurveAdaptor, c2: CurveAdaptor) -> Self {
        Self {
            curv1: c1.clone(),
            curv2: c2.clone(),
            point: Pnt::default(),
            choix: 0,
            error: None,
        }
    }

    pub fn set_choix(&mut self, choix: i32) {
        self.choix = choix;
    }

    /// `Blend_CurvPointFuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        2
    }

    pub fn nb_equations(&self) -> i32 {
        2
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        //, ref;
        let r = self.curv1.d1(x[1])?;
        let mut ptcur1 = r.p;
        let mut d1cur1 = r.d1;
        let mut nplan = d1cur1.normalized()?.xyz();
        let mut the_d = -(nplan.dot(ptcur1.xyz()));
        let r = self.curv2.d1(x[2])?;
        let mut ptcur2 = r.p;
        f[1] = nplan.dot(self.point.xyz()) + the_d;
        f[2] = nplan.dot(ptcur2.xyz()) + the_d;
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.curv1.d2(x[1])?;
        let mut ptcur1 = r.p;
        let mut d1cur1 = r.d1;
        let mut d2cur1 = r.d2;
        let mut normd1cur1 = d1cur1.magnitude();
        let mut unsurnormd1cur1 = 1.0 / normd1cur1;
        let mut nplan = d1cur1 * unsurnormd1cur1;
        let mut dnplan = linear1_plus(-nplan.dot(&d2cur1), nplan, d2cur1);
        dnplan.multiply(unsurnormd1cur1);
        let mut dthe_d = -nplan.xyz().dot(d1cur1.xyz()) - dnplan.xyz().dot(ptcur1.xyz());
        d[(1, 1)] = dnplan.xyz().dot(self.point.xyz()) + dthe_d;
        d[(1, 2)] = 0.0;
        let r = self.curv2.d1(x[2])?;
        let mut ptcur2 = r.p;
        let mut d1cur2 = r.d1;
        d[(2, 1)] = dnplan.xyz().dot(ptcur2.xyz()) + dthe_d;
        d[(2, 2)] = nplan.dot(&d1cur2);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        self.value(x, f)?;
        self.derivatives(x, d)?;
        Ok(true)
    }

    pub fn set_point(&mut self, p: Pnt) -> Result<()> {
        self.point = p;
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.curv1.resolution(tol)?;
        tolerance[2] = self.curv2.resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.curv1.first_parameter();
        sup_bound[1] = self.curv1.last_parameter();
        inf_bound[2] = self.curv2.first_parameter();
        sup_bound[2] = self.curv2.last_parameter();
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 2);
        self.value(sol, &mut valsol)?;
        Ok(valsol[1].abs() <= tol && valsol[2].abs() <= tol)
    }
}

occt_blend::blend_function_set!(CurvPointRadInv);
occt_blend::blend_func_inv!(BlendCurvPointFuncInv, CurvPointRadInv);
