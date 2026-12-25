// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ConstThroatInv`. Finds the section of a chamfer of constant throat that touches a curve on one surface.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Vec3};
use occt_math::{Matrix, Vector};

use crate::blend_func::BlendFuncGenChamfInv;
use crate::error::{Error, Result, NULL};
use crate::linear::linear2;

/// Finds the section of a chamfer of constant throat that touches a curve on one surface.
pub struct BlendFuncConstThroatInv {
    pub(crate) base: BlendFuncGenChamfInv,
    pub(crate) throat: f64,
    pub(crate) param: f64,
    pub(crate) sign1: f64,
    pub(crate) sign2: f64,
    pub(crate) ptgui: Pnt,
    pub(crate) nplan: Vec3,
    pub(crate) normtg: f64,
    pub(crate) the_d: f64,
    pub(crate) d1gui: Vec3,
    pub(crate) d2gui: Vec3,
    pub(crate) pts1: Pnt,
    pub(crate) pts2: Pnt,
    pub(crate) d1u1: Vec3,
    pub(crate) d1v1: Vec3,
    pub(crate) d1u2: Vec3,
    pub(crate) d1v2: Vec3,
    pub(crate) error: Option<Error>,
}

impl BlendFuncConstThroatInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            base: BlendFuncGenChamfInv::new(s1.clone(), s2.clone(), c.clone()),
            throat: 0.0,
            param: 0.0,
            sign1: 0.0,
            sign2: 0.0,
            ptgui: Pnt::default(),
            nplan: Vec3::default(),
            normtg: 0.0,
            the_d: 0.0,
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            pts1: Pnt::default(),
            pts2: Pnt::default(),
            d1u1: Vec3::default(),
            d1v1: Vec3::default(),
            d1u2: Vec3::default(),
            d1v2: Vec3::default(),
            error: None,
        }
    }

    pub fn set(&mut self, the_throat: f64, _a1: f64, choix: i32) {
        // double dis1,dis2;
        self.throat = the_throat;
        self.base.choix = choix;
        match self.base.choix {
            1 | 2 => {
                self.sign1 = -1.0;
                self.sign2 = -1.0;
            }
            3 | 4 => {
                self.sign1 = 1.0;
                self.sign2 = -1.0;
            }
            5 | 6 => {
                self.sign1 = 1.0;
                self.sign2 = 1.0;
            }
            7 | 8 => {
                self.sign1 = -1.0;
                self.sign2 = 1.0;
            }
            _ => {
                self.sign1 = -1.0;
                self.sign2 = -1.0;
            }
        }
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 4);
        self.value(sol, &mut valsol)?;
        Ok(valsol[1].abs() <= tol
            && valsol[2].abs() <= tol
            && valsol[3].abs() <= tol * tol
            && valsol[4].abs() <= tol * tol)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.base.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        self.param = x[2];
        let r = self.base.curv.d2(self.param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        self.the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        let mut xx = Vector::new(1, 4);
        if self.base.first {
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
        self.pts1 = self.base.surf1.d0(xx[1], xx[2])?;
        self.pts2 = self.base.surf2.d0(xx[3], xx[4])?;
        f[1] = self.nplan.xyz().dot(self.pts1.xyz()) + self.the_d;
        f[2] = self.nplan.xyz().dot(self.pts2.xyz()) + self.the_d;
        let ptmid = Pnt::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0));
        let vmid = Vec3::from_points(&self.ptgui, &ptmid);
        f[3] = vmid.square_magnitude() - self.throat * self.throat;
        let vref1 = Vec3::from_points(&self.ptgui, &self.pts1);
        let vref2 = Vec3::from_points(&self.ptgui, &self.pts2);
        f[4] = vref1.square_magnitude() - vref2.square_magnitude();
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
        let r = self.base.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        let v2d = r.d1;
        // corde1.SetParam(X(2));
        // corde2.SetParam(X(2));
        self.param = x[2];
        let r = self.base.curv.d2(self.param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        self.the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        let dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        let mut temp1 = Vec3::default();
        temp1.set_xyz(self.pts1.xyz() - self.ptgui.xyz());
        let mut temp2 = Vec3::default();
        temp2.set_xyz(self.pts2.xyz() - self.ptgui.xyz());
        let mut tempmid = Vec3::default();
        tempmid.set_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz());
        // x1(1) = p2d.X(); x1(2) = p2d.Y();
        // x2(1) = X(3); x2(2) = X(4);
        if self.base.first {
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
        let r = self.base.surf1.d1(xx[1], xx[2])?;
        self.pts1 = r.p;
        self.d1u1 = r.d1u;
        self.d1v1 = r.d1v;
        let r = self.base.surf2.d1(xx[3], xx[4])?;
        self.pts2 = r.p;
        self.d1u2 = r.d1u;
        self.d1v2 = r.d1v;
        if self.base.first {
            // p2d = pts est sur surf1
            // ptgui = corde1.PointOnGuide();
            // nplan = corde1.NPlan();
            temp = linear2(v2d.x(), self.d1u1, v2d.y(), self.d1v1);
            d[(1, 1)] = self.nplan.dot(&temp);
            d[(2, 1)] = 0.0;
            d[(3, 1)] = Vec3::from_points(&self.ptgui, &self.pts1).dot(&temp);
            d[(4, 1)] = 2.0 * (Vec3::from_points(&self.ptgui, &self.pts1).dot(&temp));
            d[(1, 3)] = 0.0;
            d[(1, 4)] = 0.0;
            d[(2, 3)] = self.nplan.dot(&self.d1u2);
            d[(2, 4)] = self.nplan.dot(&self.d1v2);
            d[(3, 3)] =
                Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1u2);
            d[(3, 4)] =
                Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1v2);
            d[(4, 3)] = -2.0 * Vec3::from_points(&self.ptgui, &self.pts2).dot(&self.d1u2);
            d[(4, 4)] = -2.0 * Vec3::from_points(&self.ptgui, &self.pts2).dot(&self.d1v2);
        } else {
            // surf1->D1(x1(1),x1(2),pts,d1u,d1v);
            //  p2d = pts est sur surf2
            // ptgui = corde2.PointOnGuide();
            // nplan = corde2.NPlan();
            temp = linear2(v2d.x(), self.d1u2, v2d.y(), self.d1v2);
            d[(1, 1)] = 0.0;
            d[(2, 1)] = self.nplan.dot(&temp);
            d[(3, 1)] = Vec3::from_points(&self.ptgui, &self.pts2).dot(&temp);
            d[(4, 1)] = -2.0 * (Vec3::from_points(&self.ptgui, &self.pts2).dot(&temp));
            d[(1, 3)] = self.nplan.dot(&self.d1u1);
            d[(1, 4)] = self.nplan.dot(&self.d1v1);
            d[(2, 3)] = 0.0;
            d[(2, 4)] = 0.0;
            d[(3, 3)] =
                Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1u1);
            d[(3, 4)] =
                Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1v1);
            d[(4, 3)] = 2.0 * Vec3::from_points(&self.ptgui, &self.pts1).dot(&self.d1u1);
            d[(4, 4)] = 2.0 * Vec3::from_points(&self.ptgui, &self.pts1).dot(&self.d1v1);
        }
        // surf2->D1(x1(1),x1(2),pts,d1u,d1v);
        d[(1, 2)] = dnplan.dot(&temp1) - self.nplan.dot(&self.d1gui);
        d[(2, 2)] = dnplan.dot(&temp2) - self.nplan.dot(&self.d1gui);
        d[(3, 2)] = -2.0 * self.d1gui.dot(&tempmid);
        d[(4, 2)] = 2.0 * self.d1gui.dot(&temp1) - 2.0 * self.d1gui.dot(&temp2);
        Ok(true)
    }

    /// `Blend_FuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        4
    }

    pub fn nb_equations(&self) -> i32 {
        self.base.nb_equations()
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        self.value(x, f)?;
        self.derivatives(x, d)?;
        Ok(true)
    }

    pub fn set_curve(&mut self, on_first: bool, c_on_surf: &Curve2dAdaptor) -> Result<()> {
        self.base.set_curve(on_first, c_on_surf)
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        self.base.get_tolerance(tolerance, tol)
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        self.base.get_bounds(inf_bound, sup_bound)
    }
}

crate::blend_function_set!(BlendFuncConstThroatInv);
crate::blend_func_inv!(BlendFuncInv, BlendFuncConstThroatInv);
