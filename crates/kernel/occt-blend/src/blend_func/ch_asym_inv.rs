// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ChAsymInv`. Finds the section of a chamfer by distance and angle that touches a curve on one surface.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Matrix, Vector};

use crate::error::{Error, Result, NULL};

/// Finds the section of a chamfer by distance and angle that touches a curve on one surface.
pub struct BlendFuncChAsymInv {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    dist1: f64,
    angle: f64,
    tgang: f64,
    curv: CurveAdaptor,
    csurf: Option<Curve2dAdaptor>,
    choix: i32,
    first: bool,
    fx: Vector,
    dx: Matrix,
    error: Option<Error>,
}

impl BlendFuncChAsymInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            dist1: f64::MAX,
            angle: f64::MAX,
            tgang: f64::MAX,
            curv: c.clone(),
            csurf: None,
            choix: 0,
            first: false,
            fx: Vector::new(1, 4),
            dx: Matrix::new(1, 4, 1, 4),
            error: None,
        }
    }

    pub fn set(&mut self, dist1: f64, angle: f64, choix: i32) {
        self.dist1 = dist1.abs();
        self.angle = angle;
        self.tgang = angle.tan();
        self.choix = choix;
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

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 4);
        let pts1: Pnt;
        let pts2: Pnt;
        let d1u1: Vec3;
        let d1v1: Vec3;
        let r = self.curv.d1(sol[2])?;
        let d1gui = r.d1;
        let nplan = d1gui.normalized()?;
        let pt2d = self.csurf.as_ref().ok_or(NULL)?.value(sol[1])?;
        if self.first {
            let r = self.surf1.d1(pt2d.x(), pt2d.y())?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            pts2 = self.surf2.value(sol[3], sol[4])?;
        } else {
            let r = self.surf1.d1(sol[3], sol[4])?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            pts2 = self.surf2.value(pt2d.x(), pt2d.y())?;
        }
        let nsurf1 = d1u1.crossed(&d1v1);
        let tsurf1 = nsurf1.crossed(&nplan);
        let s1s2 = Vec3::from_points(&pts1, &pts2);
        // ,F4;
        let p_sca_inv = 1.0 / tsurf1.dot(&s1s2);
        let nordu1 = d1u1.magnitude();
        let nordv1 = d1v1.magnitude();
        let temp = 2.0 * (nordu1 + nordv1) * s1s2.magnitude() + 2.0 * nordu1 * nordv1;
        self.value(sol, &mut valsol)?;
        Ok(valsol[1].abs() < tol
            && valsol[2].abs() < tol
            && valsol[3].abs() < 2.0 * self.dist1 * tol
            && valsol[4].abs() < tol * (1.0 + self.tgang) * p_sca_inv.abs() * temp)
    }

    pub fn compute_values(&mut self, x: &Vector, deg_f: i32, deg_l: i32) -> Result<bool> {
        if deg_f > deg_l {
            return Ok(false);
        }
        let mut nplan: Vec3;
        let mut dnplan = Vec3::default();
        let d1gui: Vec3;
        let d1u1: Vec3;
        let d1v1: Vec3;
        let mut d2u1 = Vec3::default();
        let mut d2v1 = Vec3::default();
        let mut d2uv1 = Vec3::default();
        let mut d1u2 = Vec3::default();
        let mut d1v2 = Vec3::default();
        let pts1: Pnt;
        let pts2: Pnt;
        let ptgui: Pnt;
        let mut normg = 0.0;
        let pt2d: Pnt2d;
        let mut v2d = Vec2d::default();
        if (deg_f == 0) && (deg_l == 0) {
            let r = self.curv.d1(x[2])?;
            ptgui = r.p;
            d1gui = r.d1;
            nplan = d1gui.normalized()?;
            if self.choix % 2 != 0 {
                nplan.reverse();
            }
            pt2d = self.csurf.as_ref().ok_or(NULL)?.value(x[1])?;
            if self.first {
                let r = self.surf1.d1(pt2d.x(), pt2d.y())?;
                pts1 = r.p;
                d1u1 = r.d1u;
                d1v1 = r.d1v;
                pts2 = self.surf2.value(x[3], x[4])?;
            } else {
                let r = self.surf1.d1(x[3], x[4])?;
                pts1 = r.p;
                d1u1 = r.d1u;
                d1v1 = r.d1v;
                pts2 = self.surf2.value(pt2d.x(), pt2d.y())?;
            }
        } else {
            let r = self.curv.d2(x[2])?;
            ptgui = r.p;
            d1gui = r.d1;
            let d2gui = r.d2;
            nplan = d1gui.normalized()?;
            normg = d1gui.magnitude();
            dnplan = (d2gui - (nplan * nplan.dot(&d2gui))).divided(normg);
            if self.choix % 2 != 0 {
                nplan.reverse();
                dnplan.reverse();
                normg = -normg;
            }
            let r = self.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
            pt2d = r.p;
            v2d = r.d1;
            if self.first {
                let r = self.surf1.d2(pt2d.x(), pt2d.y())?;
                pts1 = r.p;
                d1u1 = r.d1u;
                d1v1 = r.d1v;
                d2u1 = r.d2u;
                d2v1 = r.d2v;
                d2uv1 = r.d2uv;
                let r = self.surf2.d1(x[3], x[4])?;
                pts2 = r.p;
                d1u2 = r.d1u;
                d1v2 = r.d1v;
            } else {
                let r = self.surf1.d2(x[3], x[4])?;
                pts1 = r.p;
                d1u1 = r.d1u;
                d1v1 = r.d1v;
                d2u1 = r.d2u;
                d2v1 = r.d2v;
                d2uv1 = r.d2uv;
                let r = self.surf2.d1(pt2d.x(), pt2d.y())?;
                pts2 = r.p;
                d1u2 = r.d1u;
                d1v2 = r.d1v;
            }
        }
        let nps1 = Vec3::from_points(&ptgui, &pts1);
        let s1s2 = Vec3::from_points(&pts1, &pts2);
        let nsurf1 = d1u1.crossed(&d1v1);
        let tsurf1 = nsurf1.crossed(&nplan);
        let p_sca_inv = 1.0 / s1s2.dot(&tsurf1);
        let f4 = nplan.dot(&tsurf1.crossed(&s1s2)) * p_sca_inv;
        if deg_f == 0 {
            let dist = ptgui.xyz().dot(nplan.xyz());
            self.fx[1] = pts1.xyz().dot(nplan.xyz()) - dist;
            self.fx[2] = pts2.xyz().dot(nplan.xyz()) - dist;
            self.fx[3] = self.dist1 * self.dist1 - nps1.square_magnitude();
            self.fx[4] = self.tgang - f4;
        }
        if deg_l == 1 {
            let dwtsurf1: Vec3;
            let mut temp_vec: Vec3;
            let mut temp: f64;
            let nps2 = Vec3::from_points(&ptgui, &pts2);
            if self.first {
                let dw1pts1 = d1u1 * v2d.x() + (d1v1 * v2d.y());
                let dw1du1 = d2u1 * v2d.x() + (d2uv1 * v2d.y());
                let dw1dv1 = d2uv1 * v2d.x() + (d2v1 * v2d.y());
                let dw1csurf = (dw1du1.crossed(&d1v1) + d1u1.crossed(&dw1dv1)).crossed(&nplan);
                dwtsurf1 = nsurf1.crossed(&dnplan);
                self.dx[(1, 1)] = nplan.dot(&dw1pts1);
                self.dx[(1, 2)] = dnplan.dot(&nps1) - normg;
                self.dx[(1, 3)] = 0.0;
                self.dx[(1, 4)] = 0.0;
                self.dx[(2, 1)] = 0.0;
                self.dx[(2, 2)] = dnplan.dot(&nps2) - normg;
                self.dx[(2, 3)] = nplan.dot(&d1u2);
                self.dx[(2, 4)] = nplan.dot(&d1v2);
                temp_vec = nps1 * 2.0;
                self.dx[(3, 1)] = -dw1pts1.dot(&temp_vec);
                self.dx[(3, 2)] = d1gui.dot(&temp_vec);
                self.dx[(3, 3)] = 0.0;
                self.dx[(3, 4)] = 0.0;
                temp = f4 * (dw1csurf.dot(&s1s2) - tsurf1.dot(&dw1pts1));
                temp += nplan.dot(&(tsurf1.crossed(&dw1pts1) - dw1csurf.crossed(&s1s2)));
                self.dx[(4, 1)] = p_sca_inv * temp;
                temp = f4 * dwtsurf1.dot(&s1s2);
                temp -= dnplan.dot(&temp_vec) + nplan.dot(&dwtsurf1.crossed(&s1s2));
                self.dx[(4, 2)] = p_sca_inv * temp;
                temp = f4 * tsurf1.dot(&d1u2) - nplan.dot(&tsurf1.crossed(&d1u2));
                self.dx[(4, 3)] = p_sca_inv * temp;
                temp = f4 * tsurf1.dot(&d1v2) - nplan.dot(&tsurf1.crossed(&d1v2));
                self.dx[(4, 4)] = p_sca_inv * temp;
            } else {
                let d1utsurf1 = (d2u1.crossed(&d1v1) + d1u1.crossed(&d2uv1)).crossed(&nplan);
                let d1vtsurf1 = (d2uv1.crossed(&d1v1) + d1u1.crossed(&d2v1)).crossed(&nplan);
                let dw2pts2 = d1u2 * v2d.x() + (d1v2 * v2d.y());
                dwtsurf1 = nsurf1.crossed(&dnplan);
                self.dx[(1, 1)] = 0.0;
                self.dx[(1, 2)] = dnplan.dot(&nps1) - normg;
                self.dx[(1, 3)] = nplan.dot(&d1u1);
                self.dx[(1, 4)] = nplan.dot(&d1v1);
                self.dx[(2, 1)] = nplan.dot(&dw2pts2);
                self.dx[(2, 2)] = dnplan.dot(&nps2) - normg;
                self.dx[(2, 3)] = 0.0;
                self.dx[(2, 4)] = 0.0;
                temp_vec = nps1 * 2.0;
                self.dx[(3, 1)] = 0.0;
                self.dx[(3, 2)] = d1gui.dot(&temp_vec);
                temp_vec.reverse();
                self.dx[(3, 3)] = d1u1.dot(&temp_vec);
                self.dx[(3, 4)] = d1v1.dot(&temp_vec);
                temp = f4 * tsurf1.dot(&dw2pts2) - nplan.dot(&tsurf1.crossed(&dw2pts2));
                self.dx[(4, 1)] = p_sca_inv * temp;
                temp = f4 * dwtsurf1.dot(&s1s2);
                temp -= dnplan.dot(&temp_vec) + nplan.dot(&dwtsurf1.crossed(&s1s2));
                self.dx[(4, 2)] = p_sca_inv * temp;
                temp = f4 * (d1utsurf1.dot(&s1s2) - tsurf1.dot(&d1u1));
                temp += nplan.dot(&(tsurf1.crossed(&d1u1) - d1utsurf1.crossed(&s1s2)));
                self.dx[(4, 3)] = p_sca_inv * temp;
                temp = f4 * (d1vtsurf1.dot(&s1s2) - tsurf1.dot(&d1v1));
                temp += nplan.dot(&(tsurf1.crossed(&d1v1) - d1vtsurf1.crossed(&s1s2)));
                self.dx[(4, 4)] = p_sca_inv * temp;
            }
        }
        Ok(true)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let error = self.compute_values(x, 0, 0)?;
        *f = self.fx.clone();
        Ok(error)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let error = self.compute_values(x, 1, 1)?;
        *d = self.dx.clone();
        Ok(error)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let error = self.compute_values(x, 0, 1)?;
        *f = self.fx.clone();
        *d = self.dx.clone();
        Ok(error)
    }

    /// `Blend_FuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        4
    }
}

crate::blend_function_set!(BlendFuncChAsymInv);
crate::blend_func_inv!(BlendFuncInv, BlendFuncChAsymInv);
