// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ChamfInv`. Finds the section of a chamfer by two distances that touches a curve on one surface.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Vec2d, Vec3};
use occt_math::{Matrix, Vector};

use crate::blend_func::{BlendFuncCorde, BlendFuncGenChamfInv};
use crate::error::{Error, Result, NULL};
use crate::linear::linear2;

/// Finds the section of a chamfer by two distances that touches a curve on one surface.
pub struct BlendFuncChamfInv {
    base: BlendFuncGenChamfInv,
    corde1: BlendFuncCorde,
    corde2: BlendFuncCorde,
    error: Option<Error>,
}

impl BlendFuncChamfInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            base: BlendFuncGenChamfInv::new(s1.clone(), s2.clone(), c.clone()),
            corde1: BlendFuncCorde::new(s1.clone(), c.clone()),
            corde2: BlendFuncCorde::new(s2.clone(), c.clone()),
            error: None,
        }
    }

    pub fn set(&mut self, dist1: f64, dist2: f64, choix: i32) {
        let dis1: f64;
        let dis2: f64;
        self.base.choix = choix;
        match self.base.choix {
            1 | 2 => {
                dis1 = -dist1;
                dis2 = -dist2;
            }
            3 | 4 => {
                dis1 = dist1;
                dis2 = -dist2;
            }
            5 | 6 => {
                dis1 = dist1;
                dis2 = dist2;
            }
            7 | 8 => {
                dis1 = -dist1;
                dis2 = dist2;
            }
            _ => {
                dis1 = -dist1;
                dis2 = -dist2;
            }
        }
        self.corde1.set_dist(dis1);
        self.corde2.set_dist(dis2);
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let r = self.base.csurf.as_ref().ok_or(NULL)?.d1(sol[1])?;
        let p2d = r.p;
        let mut sol1 = Vector::new(1, 2);
        let mut sol2 = Vector::new(1, 2);
        let mut issol: bool;
        sol1[1] = p2d.x();
        sol1[2] = p2d.y();
        sol2[1] = sol[3];
        sol2[2] = sol[4];
        if self.base.first {
            issol = self.corde1.is_solution(&sol1, tol)?;
            issol = issol && self.corde2.is_solution(&sol2, tol)?;
        } else {
            issol = self.corde1.is_solution(&sol2, tol)?;
            issol = issol && self.corde2.is_solution(&sol1, tol)?;
        }
        Ok(issol)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.base.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        self.corde1.set_param(x[2])?;
        self.corde2.set_param(x[2])?;
        let mut x1 = Vector::new(1, 2);
        let mut f1 = Vector::new(1, 2);
        let mut x2 = Vector::new(1, 2);
        let mut f2 = Vector::new(1, 2);
        x1[1] = p2d.x();
        x1[2] = p2d.y();
        x2[1] = x[3];
        x2[2] = x[4];
        if self.base.first {
            self.corde1.value(&x1, &mut f1)?;
            self.corde2.value(&x2, &mut f2)?;
        } else {
            self.corde1.value(&x2, &mut f1)?;
            self.corde2.value(&x1, &mut f2)?;
        }
        f[1] = f1[1];
        f[2] = f1[2];
        f[3] = f2[1];
        f[4] = f2[2];
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let _i: i32;
        let _j: i32;
        let df1: Vec2d;
        let df2: Vec2d;
        let pts: Pnt;
        let ptgui: Pnt;
        let d1u: Vec3;
        let d1v: Vec3;
        let nplan: Vec3;
        let mut x1 = Vector::new(1, 2);
        let mut x2 = Vector::new(1, 2);
        let mut d1 = Matrix::new(1, 2, 1, 2);
        let mut d2 = Matrix::new(1, 2, 1, 2);
        let r = self.base.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        let v2d = r.d1;
        self.corde1.set_param(x[2])?;
        self.corde2.set_param(x[2])?;
        x1[1] = p2d.x();
        x1[2] = p2d.y();
        x2[1] = x[3];
        x2[2] = x[4];
        if self.base.first {
            // The curve lies on the first surface.
            ptgui = self.corde1.point_on_guide()?;
            nplan = self.corde1.n_plan()?;
            self.corde2.derivatives(&x2, &mut d2)?;
            df1 = self.corde1.der_fguide(&x1)?;
            df2 = self.corde2.der_fguide(&x2)?;
            let r = self.base.surf1.d1(x1[1], x1[2])?;
            pts = r.p;
            d1u = r.d1u;
            d1v = r.d1v;
        } else {
            // The curve lies on the second surface.
            ptgui = self.corde2.point_on_guide()?;
            nplan = self.corde2.n_plan()?;
            self.corde1.derivatives(&x2, &mut d1)?;
            df1 = self.corde1.der_fguide(&x2)?;
            df2 = self.corde2.der_fguide(&x1)?;
            let r = self.base.surf2.d1(x1[1], x1[2])?;
            pts = r.p;
            d1u = r.d1u;
            d1v = r.d1v;
        }
        // Derivatives by the parameter of the curve.
        let temp = linear2(v2d.x(), d1u, v2d.y(), d1v);
        if self.base.first {
            d[(1, 1)] = nplan.dot(&temp);
            d[(2, 1)] = 2.0 * (Vec3::from_points(&ptgui, &pts).dot(&temp));
            d[(3, 1)] = 0.0;
            d[(4, 1)] = 0.0;
        } else {
            d[(1, 1)] = 0.0;
            d[(2, 1)] = 0.0;
            d[(3, 1)] = nplan.dot(&temp);
            d[(4, 1)] = 2.0 * (Vec3::from_points(&ptgui, &pts).dot(&temp));
        }
        // Derivatives by the parameter of the guide.
        d[(1, 2)] = df1.x();
        d[(2, 2)] = df1.y();
        d[(3, 2)] = df2.x();
        d[(4, 2)] = df2.y();
        // Derivatives by U and V.
        if self.base.first {
            for i in 1..3 {
                for j in 3..5 {
                    d[(i, j)] = 0.0;
                    d[(i + 2, j)] = d2[(i, j - 2)];
                }
            }
        } else {
            for i in 1..3 {
                for j in 3..5 {
                    d[(i, j)] = d1[(i, j - 2)];
                    d[(i + 2, j)] = 0.0;
                }
            }
        }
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

crate::blend_function_set!(BlendFuncChamfInv);
crate::blend_func_inv!(BlendFuncInv, BlendFuncChamfInv);
