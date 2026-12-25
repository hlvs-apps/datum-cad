// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_Chamfer`. A chamfer by two distances from the spine.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Vec2d, Vec3};
use occt_math::{Matrix, Vector};

use crate::blend_func::gen_chamfer::gen_chamfer_methods;
use crate::blend_func::{BlendFuncCorde, BlendFuncGenChamfer};
use crate::error::{Error, Result};
use crate::linear::std_min;

/// A chamfer by two distances from the spine.
pub struct BlendFuncChamfer {
    base: BlendFuncGenChamfer,
    corde1: BlendFuncCorde,
    corde2: BlendFuncCorde,
    error: Option<Error>,
}

impl BlendFuncChamfer {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, cg: CurveAdaptor) -> Self {
        Self {
            base: BlendFuncGenChamfer::new(s1.clone(), s2.clone(), cg.clone()),
            corde1: BlendFuncCorde::new(s1.clone(), cg.clone()),
            corde2: BlendFuncCorde::new(s2.clone(), cg.clone()),
            error: None,
        }
    }

    pub fn set(&mut self, dist1: f64, dist2: f64, choix: i32) {
        self.corde1.set_dist(dist1);
        self.corde2.set_dist(dist2);
        self.base.choix = choix;
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        self.corde1.set_param(param)?;
        self.corde2.set_param(param)?;
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut sol1 = Vector::new(1, 2);
        let mut sol2 = Vector::new(1, 2);
        sol1[1] = sol[1];
        sol1[2] = sol[2];
        sol2[1] = sol[3];
        sol2[2] = sol[4];
        let mut issol = self.corde1.is_solution(&sol1, tol)?;
        issol = issol && self.corde2.is_solution(&sol2, tol)?;
        self.base.tol = tol;
        if issol {
            self.base.distmin = std_min(
                self.base.distmin,
                self.corde1.point_on_s().distance(&self.corde2.point_on_s()),
            );
        }
        Ok(issol)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let mut x_b = Vector::new(1, 2);
        let mut f_b = Vector::new(1, 2);
        x_b[1] = x[1];
        x_b[2] = x[2];
        self.corde1.value(&x_b, &mut f_b)?;
        f[1] = f_b[1];
        f[2] = f_b[2];
        x_b[1] = x[3];
        x_b[2] = x[4];
        self.corde2.value(&x_b, &mut f_b)?;
        f[3] = f_b[1];
        f[4] = f_b[2];
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let _i: i32;
        let _j: i32;
        let mut x_b = Vector::new(1, 2);
        let mut d_b = Matrix::new(1, 2, 1, 2);
        x_b[1] = x[1];
        x_b[2] = x[2];
        self.corde1.derivatives(&x_b, &mut d_b)?;
        for i in 1..3 {
            for j in 1..3 {
                d[(i, j)] = d_b[(i, j)];
                d[(i, j + 2)] = 0.0;
            }
        }
        x_b[1] = x[3];
        x_b[2] = x[4];
        self.corde2.derivatives(&x_b, &mut d_b)?;
        for i in 1..3 {
            for j in 1..3 {
                d[(i + 2, j + 2)] = d_b[(i, j)];
                d[(i + 2, j)] = 0.0;
            }
        }
        Ok(true)
    }

    pub fn point_on_s1(&self) -> Pnt {
        self.corde1.point_on_s()
    }

    pub fn point_on_s2(&self) -> Pnt {
        self.corde2.point_on_s()
    }

    pub fn is_tangency_point(&self) -> bool {
        self.corde1.is_tangency_point() && self.corde2.is_tangency_point()
    }

    pub fn tangent_on_s1(&self) -> Result<Vec3> {
        Ok(self.corde1.tangent_on_s()?)
    }

    pub fn tangent_on_s2(&self) -> Result<Vec3> {
        Ok(self.corde2.tangent_on_s()?)
    }

    pub fn tangent_2d_on_s1(&self) -> Result<Vec2d> {
        Ok(self.corde1.tangent_2d_on_s()?)
    }

    pub fn tangent_2d_on_s2(&self) -> Result<Vec2d> {
        Ok(self.corde2.tangent_2d_on_s()?)
    }

    pub fn tangent(&self, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        let mut rev_f = false;
        let mut rev_l = false;
        let _ptgui = self.corde1.point_on_guide()?;
        let nplan = self.corde1.n_plan()?;
        let r = self.base.surf1.d1(u1, v1)?;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let nm_f = d1u1.crossed(&d1v1);
        let r = self.base.surf2.d1(u2, v2)?;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let nm_l = d1u2.crossed(&d1v2);
        let mut tg_f = nplan.crossed(&nm_f).normalized()?;
        let mut tg_l = nplan.crossed(&nm_l).normalized()?;
        if (self.base.choix == 2) || (self.base.choix == 5) {
            rev_f = true;
            rev_l = true;
        }
        if (self.base.choix == 4) || (self.base.choix == 7) {
            rev_l = true;
        }
        if (self.base.choix == 3) || (self.base.choix == 8) {
            rev_f = true;
        }
        if rev_f {
            tg_f.reverse();
        }
        if rev_l {
            tg_l.reverse();
        }
        Ok((tg_f, tg_l, nm_f, nm_l))
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Err(Error::NotImplemented("BlendFunc_Chamfer::GetSectionSize"))
    }
}

gen_chamfer_methods!(BlendFuncChamfer, base);

crate::blend_function_set!(BlendFuncChamfer);
crate::blend_app_function!(BlendFuncChamfer);
crate::blend_function!(BlendFuncChamfer);
