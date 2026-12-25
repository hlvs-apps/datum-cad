// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ConstThroatWithPenetrationInv`. Finds the section of a chamfer of constant throat with penetration that touches a curve on one surface.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::Vec3;
use occt_math::{Matrix, Vector};

use crate::blend_func::BlendFuncConstThroatInv;
use crate::error::{Error, Result, NULL};
use crate::linear::linear2;

/// Finds the section of a chamfer of constant throat with penetration that touches a curve on one surface.
pub struct BlendFuncConstThroatWithPenetrationInv {
    base: BlendFuncConstThroatInv,
    error: Option<Error>,
}

impl BlendFuncConstThroatWithPenetrationInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            base: BlendFuncConstThroatInv::new(s1.clone(), s2.clone(), c.clone()),
            error: None,
        }
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 4);
        self.value(sol, &mut valsol)?;
        Ok(valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= tol * tol && valsol[4].abs() <= tol)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.base.base.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        self.base.param = x[2];
        let r = self.base.base.curv.d2(self.base.param)?;
        self.base.ptgui = r.p;
        self.base.d1gui = r.d1;
        self.base.d2gui = r.d2;
        self.base.normtg = self.base.d1gui.magnitude();
        self.base.nplan = self.base.d1gui.normalized()?;
        self.base.the_d = -(self.base.nplan.xyz().dot(self.base.ptgui.xyz()));
        let mut xx = Vector::new(1, 4);
        if self.base.base.first {
            xx[1] = p2d.x();
            xx[2] = p2d.y();
            xx[3] = x[3];
            xx[4] = x[4];
        } else {
            xx[1] = x[3];
            xx[2] = x[4];
            xx[3] = p2d.x();
            xx[4] = p2d.y();
        }
        self.base.pts1 = self.base.base.surf1.d0(xx[1], xx[2])?;
        self.base.pts2 = self.base.base.surf2.d0(xx[3], xx[4])?;
        f[1] = self.base.nplan.xyz().dot(self.base.pts1.xyz()) + self.base.the_d;
        f[2] = self.base.nplan.xyz().dot(self.base.pts2.xyz()) + self.base.the_d;
        let vref = Vec3::from_points(&self.base.ptgui, &self.base.pts1);
        f[3] = vref.square_magnitude() - self.base.throat * self.base.throat;
        let vec12 = Vec3::from_points(&self.base.pts1, &self.base.pts2);
        f[4] = vref.dot(&vec12);
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        // int i, j;
        //, df1, df2;
        // gp_Pnt pts, ptgui;
        //, d1u, d1v, nplan;
        let temp: Vec3;
        // x1(1,2), x2(1,2);
        let mut xx = Vector::new(1, 4);
        // math_Matrix d1(1,2,1,2), d2(1,2,1,2);
        let r = self.base.base.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        let v2d = r.d1;
        // corde1.SetParam(X(2));
        // corde2.SetParam(X(2));
        self.base.param = x[2];
        let r = self.base.base.curv.d2(self.base.param)?;
        self.base.ptgui = r.p;
        self.base.d1gui = r.d1;
        self.base.d2gui = r.d2;
        self.base.normtg = self.base.d1gui.magnitude();
        self.base.nplan = self.base.d1gui.normalized()?;
        self.base.the_d = -(self.base.nplan.xyz().dot(self.base.ptgui.xyz()));
        let dnplan = linear2(
            1.0 / self.base.normtg,
            self.base.d2gui,
            -1.0 / self.base.normtg * (self.base.nplan.dot(&self.base.d2gui)),
            self.base.nplan,
        );
        let mut temp1 = Vec3::default();
        temp1.set_xyz(self.base.pts1.xyz() - self.base.ptgui.xyz());
        let mut temp2 = Vec3::default();
        temp2.set_xyz(self.base.pts2.xyz() - self.base.ptgui.xyz());
        let mut temp3 = Vec3::default();
        temp3.set_xyz(self.base.pts2.xyz() - self.base.pts1.xyz());
        // x1(1) = p2d.X(); x1(2) = p2d.Y();
        // x2(1) = X(3); x2(2) = X(4);
        if self.base.base.first {
            xx[1] = p2d.x();
            xx[2] = p2d.y();
            xx[3] = x[3];
            xx[4] = x[4];
        } else {
            xx[1] = x[3];
            xx[2] = x[4];
            xx[3] = p2d.x();
            xx[4] = p2d.y();
        }
        let r = self.base.base.surf1.d1(xx[1], xx[2])?;
        self.base.pts1 = r.p;
        self.base.d1u1 = r.d1u;
        self.base.d1v1 = r.d1v;
        let r = self.base.base.surf2.d1(xx[3], xx[4])?;
        self.base.pts2 = r.p;
        self.base.d1u2 = r.d1u;
        self.base.d1v2 = r.d1v;
        if self.base.base.first {
            // p2d = pts est sur surf1
            // ptgui = corde1.PointOnGuide();
            // nplan = corde1.NPlan();
            temp = linear2(v2d.x(), self.base.d1u1, v2d.y(), self.base.d1v1);
            d[(1, 1)] = self.base.nplan.dot(&temp);
            d[(2, 1)] = 0.0;
            // D(3,1) = 2*gp_Vec(ptgui,pts1).Dot(temp);
            d[(3, 1)] = 2.0 * temp1.dot(&temp);
            // D(4,1) = temp.Dot(gp_Vec(pts1,pts2)) - temp.Dot(gp_Vec(ptgui,pts1));
            d[(4, 1)] = temp.dot(&temp3) - temp.dot(&temp1);
            d[(1, 3)] = 0.0;
            d[(1, 4)] = 0.0;
            d[(2, 3)] = self.base.nplan.dot(&self.base.d1u2);
            d[(2, 4)] = self.base.nplan.dot(&self.base.d1v2);
            d[(3, 3)] = 0.0;
            d[(3, 4)] = 0.0;
            // D(4,3) = gp_Vec(ptgui,pts1).Dot(d1u2);
            d[(4, 3)] = temp1.dot(&self.base.d1u2);
            // D(4,4) = gp_Vec(ptgui,pts1).Dot(d1v2);
            d[(4, 4)] = temp1.dot(&self.base.d1v2);
        } else {
            // surf1->D1(x1(1),x1(2),pts,d1u,d1v);
            //  p2d = pts est sur surf2
            // ptgui = corde2.PointOnGuide();
            // nplan = corde2.NPlan();
            temp = linear2(v2d.x(), self.base.d1u2, v2d.y(), self.base.d1v2);
            d[(1, 1)] = 0.0;
            d[(2, 1)] = self.base.nplan.dot(&temp);
            d[(3, 1)] = 0.0;
            // D(4,1) = gp_Vec(ptgui,pts1).Dot(temp);
            d[(4, 1)] = temp1.dot(&temp);
            d[(1, 3)] = self.base.nplan.dot(&self.base.d1u1);
            d[(1, 4)] = self.base.nplan.dot(&self.base.d1v1);
            d[(2, 3)] = 0.0;
            d[(2, 4)] = 0.0;
            // D(3,3) = 2.*gp_Vec(ptgui,pts1).Dot(d1u1);
            d[(3, 3)] = 2.0 * temp1.dot(&self.base.d1u1);
            // D(3,4) = 2.*gp_Vec(ptgui,pts1).Dot(d1v1);
            d[(3, 4)] = 2.0 * temp1.dot(&self.base.d1v1);
            // D(4,3) = d1u1.Dot(gp_Vec(pts1,pts2)) - d1u1.Dot(gp_Vec(ptgui,pts1));
            d[(4, 3)] = self.base.d1u1.dot(&temp3) - self.base.d1u1.dot(&temp1);
            d[(4, 4)] = self.base.d1v1.dot(&temp3) - self.base.d1v1.dot(&temp1);
        }
        // surf2->D1(x1(1),x1(2),pts,d1u,d1v);
        d[(1, 2)] = dnplan.dot(&temp1) - self.base.nplan.dot(&self.base.d1gui);
        d[(2, 2)] = dnplan.dot(&temp2) - self.base.nplan.dot(&self.base.d1gui);
        // D(3,2) = -2.*gp_Vec(ptgui,pts1).Dot(d1gui);
        d[(3, 2)] = -2.0 * self.base.d1gui.dot(&temp1);
        // D(4,2) = -(gp_Vec(pts1,pts2).Dot(d1gui));
        d[(4, 2)] = -self.base.d1gui.dot(&temp3);
        Ok(true)
    }

    /// `Blend_FuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        4
    }

    pub fn nb_equations(&self) -> i32 {
        self.base.base.nb_equations()
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        self.value(x, f)?;
        self.derivatives(x, d)?;
        Ok(true)
    }

    pub fn set_curve(&mut self, on_first: bool, c_on_surf: &Curve2dAdaptor) -> Result<()> {
        self.base.base.set_curve(on_first, c_on_surf)
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        self.base.base.get_tolerance(tolerance, tol)
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        self.base.base.get_bounds(inf_bound, sup_bound)
    }

    /// `BlendFunc_ConstThroatInv::Set(theThroat, , Choix)`. The second length is not used.
    pub fn set(&mut self, the_throat: f64, dist2: f64, choix: i32) {
        self.base.set(the_throat, dist2, choix);
    }
}

crate::blend_function_set!(BlendFuncConstThroatWithPenetrationInv);
crate::blend_func_inv!(BlendFuncInv, BlendFuncConstThroatWithPenetrationInv);
