// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ConstRadInv`. Finds the section of a rolling ball of constant radius that touches a curve on one surface.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::{precision, Pnt, Pnt2d, Vec3};
use occt_math::{Matrix, Vector};

use crate::blend_func::compute_normal;
use crate::error::{Error, Result, NULL};
use crate::linear::{linear1_plus, linear2, linear3, linear3_plus};

/// Finds the section of a rolling ball of constant radius that touches a curve on one surface.
pub struct BlendFuncConstRadInv {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    curv: CurveAdaptor,
    csurf: Option<Curve2dAdaptor>,
    ray1: f64,
    ray2: f64,
    choix: i32,
    first: bool,
    error: Option<Error>,
}

impl BlendFuncConstRadInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: c.clone(),
            csurf: None,
            ray1: 0.0,
            ray2: 0.0,
            choix: 0,
            first: false,
            error: None,
        }
    }

    pub fn set(&mut self, r: f64, choix: i32) {
        self.choix = choix;
        match self.choix {
            1 | 2 => {
                self.ray1 = -r;
                self.ray2 = -r;
            }
            3 | 4 => {
                self.ray1 = r;
                self.ray2 = -r;
            }
            5 | 6 => {
                self.ray1 = r;
                self.ray2 = r;
            }
            7 | 8 => {
                self.ray1 = -r;
                self.ray2 = r;
            }
            _ => {
                self.ray2 = -r;
                self.ray1 = self.ray2;
            }
        }
    }

    pub fn set_curve(&mut self, on_first: bool, c: &Curve2dAdaptor) -> Result<()> {
        self.first = on_first;
        self.csurf = Some(c.clone());
        Ok(())
    }

    pub fn nb_equations(&self) -> i32 {
        4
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
        self.value(sol, &mut valsol)?;
        Ok(
            valsol[1].abs() <= tol
                && valsol[2] * valsol[2] + valsol[3] * valsol[3] + valsol[4] * valsol[4] <= tol * tol,
        )
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.curv.d1(x[2])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let nplan = d1cur.normalized()?;
        let the_d = -(nplan.xyz().dot(ptcur.xyz()));
        let pt2d = self.csurf.as_ref().ok_or(NULL)?.value(x[1])?;
        let pts1: Pnt;
        let pts2: Pnt;
        let d1u1: Vec3;
        let d1v1: Vec3;
        let d1u2: Vec3;
        let d1v2: Vec3;
        if self.first {
            let r = self.surf1.d1(pt2d.x(), pt2d.y())?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            let r = self.surf2.d1(x[3], x[4])?;
            pts2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
        } else {
            let r = self.surf1.d1(x[3], x[4])?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            let r = self.surf2.d1(pt2d.x(), pt2d.y())?;
            pts2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
        }
        f[1] =
            (nplan.x() * (pts1.x() + pts2.x()) + nplan.y() * (pts1.y() + pts2.y()) + nplan.z() * (pts1.z() + pts2.z()))
                / 2.0
                + the_d;
        let mut ns1 = d1u1.crossed(&d1v1);
        if ns1.magnitude() < 1.0e-15 {
            if self.first {
                compute_normal(&self.surf1, pt2d, &mut ns1)?;
            } else {
                let p = Pnt2d::new(x[3], x[4]);
                compute_normal(&self.surf1, p, &mut ns1)?;
            }
        }
        let mut ns2 = d1u2.crossed(&d1v2);
        if ns2.magnitude() < 1.0e-15 {
            if !self.first {
                compute_normal(&self.surf2, pt2d, &mut ns2)?;
            } else {
                let p = Pnt2d::new(x[3], x[4]);
                compute_normal(&self.surf2, p, &mut ns2)?;
            }
        }
        let mut norm1 = nplan.crossed(&ns1).magnitude();
        let mut norm2 = nplan.crossed(&ns2).magnitude();
        if norm1 < 1.0e-15 {
            norm1 = 1.0;
        }
        if norm2 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm2 = 1.0;
        }
        ns1 = linear2(nplan.dot(&ns1) / norm1, nplan, -1.0 / norm1, ns1);
        ns2 = linear2(nplan.dot(&ns2) / norm2, nplan, -1.0 / norm2, ns2);
        let resul = linear3_plus(
            self.ray1,
            ns1,
            -1.0,
            Vec3::from_xyz(pts2.xyz()),
            -self.ray2,
            ns2,
            Vec3::from_xyz(pts1.xyz()),
        );
        f[2] = resul.x();
        f[3] = resul.y();
        f[4] = resul.z();
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let d1u1: Vec3;
        let d1v1: Vec3;
        let d1u2: Vec3;
        let d1v2: Vec3;
        let d2u1: Vec3;
        let d2v1: Vec3;
        let d2uv1: Vec3;
        let d2u2: Vec3;
        let d2v2: Vec3;
        let d2uv2: Vec3;
        let mut temp: Vec3;
        let pts1: Pnt;
        let pts2: Pnt;
        let r = self.curv.d2(x[2])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let d2cur = r.d2;
        let normtgcur = d1cur.magnitude();
        let nplan = d1cur.normalized()?;
        let the_d = -(nplan.xyz().dot(ptcur.xyz()));
        let mut dnplan = linear1_plus(the_d, nplan, d2cur);
        dnplan.divide(normtgcur);
        let r = self.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        let v2d = r.d1;
        if self.first {
            let r = self.surf1.d2(p2d.x(), p2d.y())?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            d2u1 = r.d2u;
            d2v1 = r.d2v;
            d2uv1 = r.d2uv;
            let r = self.surf2.d2(x[3], x[4])?;
            pts2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
            d2u2 = r.d2u;
            d2v2 = r.d2v;
            d2uv2 = r.d2uv;
            temp = linear2(v2d.x(), d1u1, v2d.y(), d1v1);
            d[(1, 1)] = nplan.dot(&temp) / 2.0;
            temp.set_xyz((pts1.xyz() + pts2.xyz()) * 0.5 - ptcur.xyz());
            d[(1, 2)] = dnplan.dot(&temp) - normtgcur;
            d[(1, 3)] = nplan.dot(&d1u2) / 2.0;
            d[(1, 4)] = nplan.dot(&d1v2) / 2.0;
        } else {
            let r = self.surf1.d2(x[3], x[4])?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            d2u1 = r.d2u;
            d2v1 = r.d2v;
            d2uv1 = r.d2uv;
            let r = self.surf2.d2(p2d.x(), p2d.y())?;
            pts2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
            d2u2 = r.d2u;
            d2v2 = r.d2v;
            d2uv2 = r.d2uv;
            temp = linear2(v2d.x(), d1u2, v2d.y(), d1v2);
            d[(1, 1)] = nplan.dot(&temp) / 2.0;
            temp.set_xyz((pts1.xyz() + pts2.xyz()) * 0.5 - ptcur.xyz());
            d[(1, 2)] = dnplan.dot(&temp) - normtgcur;
            d[(1, 3)] = nplan.dot(&d1u1) / 2.0;
            d[(1, 4)] = nplan.dot(&d1v1) / 2.0;
        }
        let mut ns1 = d1u1.crossed(&d1v1);
        if ns1.magnitude() < 1.0e-15 {
            if self.first {
                compute_normal(&self.surf1, p2d, &mut ns1)?;
            } else {
                let p = Pnt2d::new(x[3], x[4]);
                compute_normal(&self.surf1, p, &mut ns1)?;
            }
        }
        let mut ns2 = d1u2.crossed(&d1v2);
        if ns2.magnitude() < 1.0e-15 {
            if !self.first {
                compute_normal(&self.surf2, p2d, &mut ns2)?;
            } else {
                let p = Pnt2d::new(x[3], x[4]);
                compute_normal(&self.surf2, p, &mut ns2)?;
            }
        }
        let ncrossns1 = nplan.crossed(&ns1);
        let ncrossns2 = nplan.crossed(&ns2);
        let mut norm1 = ncrossns1.magnitude();
        let mut norm2 = ncrossns2.magnitude();
        if norm1 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm1 = 1.0;
        }
        if norm2 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm2 = 1.0;
        }
        let ndotns1 = nplan.dot(&ns1);
        let ndotns2 = nplan.dot(&ns2);
        // Derived compared to u1
        temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul1 = linear3_plus(
            -self.ray1 / norm1 * (grosterme * ndotns1 - nplan.dot(&temp)),
            nplan,
            self.ray1 * grosterme / norm1,
            ns1,
            -self.ray1 / norm1,
            temp,
            d1u1,
        );
        // Derived compared to v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul2 = linear3_plus(
            -self.ray1 / norm1 * (grosterme * ndotns1 - nplan.dot(&temp)),
            nplan,
            self.ray1 * grosterme / norm1,
            ns1,
            -self.ray1 / norm1,
            temp,
            d1v1,
        );
        if self.first {
            d[(2, 1)] = v2d.x() * resul1.x() + v2d.y() * resul2.x();
            d[(3, 1)] = v2d.x() * resul1.y() + v2d.y() * resul2.y();
            d[(4, 1)] = v2d.x() * resul1.z() + v2d.y() * resul2.z();
        } else {
            d[(2, 3)] = resul1.x();
            d[(3, 3)] = resul1.y();
            d[(4, 3)] = resul1.z();
            d[(2, 4)] = resul2.x();
            d[(3, 4)] = resul2.y();
            d[(4, 4)] = resul2.z();
        }
        // derived compared to w (parameter on guideline)
        // It is assumed that the radius is constant
        grosterme = ncrossns1.dot(&dnplan.crossed(&ns1)) / norm1 / norm1;
        resul1 = linear3(
            -self.ray1 / norm1 * (grosterme * ndotns1 - dnplan.dot(&ns1)),
            nplan,
            self.ray1 * ndotns1 / norm1,
            dnplan,
            self.ray1 * grosterme / norm1,
            ns1,
        );
        grosterme = ncrossns2.dot(&dnplan.crossed(&ns2)) / norm2 / norm2;
        resul2 = linear3(
            self.ray2 / norm2 * (grosterme * ndotns2 - dnplan.dot(&ns2)),
            nplan,
            -self.ray2 * ndotns2 / norm2,
            dnplan,
            -self.ray2 * grosterme / norm2,
            ns2,
        );
        d[(2, 2)] = resul1.x() + resul2.x();
        d[(3, 2)] = resul1.y() + resul2.y();
        d[(4, 2)] = resul1.z() + resul2.z();
        // Derived compared to u2
        temp = d2u2.crossed(&d1v2).added(&d1u2.crossed(&d2uv2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul1 = linear3(
            self.ray2 / norm2 * (grosterme * ndotns2 - nplan.dot(&temp)),
            nplan,
            -self.ray2 * grosterme / norm2,
            ns2,
            self.ray2 / norm2,
            temp,
        );
        resul1.subtract(&d1u2);
        // Derived compared to v2
        temp = d2uv2.crossed(&d1v2).added(&d1u2.crossed(&d2v2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul2 = linear3(
            self.ray2 / norm2 * (grosterme * ndotns2 - nplan.dot(&temp)),
            nplan,
            -self.ray2 * grosterme / norm2,
            ns2,
            self.ray2 / norm2,
            temp,
        );
        resul2.subtract(&d1v2);
        if !self.first {
            d[(2, 1)] = v2d.x() * resul1.x() + v2d.y() * resul2.x();
            d[(3, 1)] = v2d.x() * resul1.y() + v2d.y() * resul2.y();
            d[(4, 1)] = v2d.x() * resul1.z() + v2d.y() * resul2.z();
        } else {
            d[(2, 3)] = resul1.x();
            d[(3, 3)] = resul1.y();
            d[(4, 3)] = resul1.z();
            d[(2, 4)] = resul2.x();
            d[(3, 4)] = resul2.y();
            d[(4, 4)] = resul2.z();
        }
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let d1u1: Vec3;
        let d1v1: Vec3;
        let d1u2: Vec3;
        let d1v2: Vec3;
        let d2u1: Vec3;
        let d2v1: Vec3;
        let d2uv1: Vec3;
        let d2u2: Vec3;
        let d2v2: Vec3;
        let d2uv2: Vec3;
        let mut temp: Vec3;
        let pts1: Pnt;
        let pts2: Pnt;
        let r = self.curv.d2(x[2])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let d2cur = r.d2;
        let normtgcur = d1cur.magnitude();
        let nplan = d1cur.normalized()?;
        let the_d = -(nplan.xyz().dot(ptcur.xyz()));
        let mut dnplan = linear1_plus(-nplan.dot(&d2cur), nplan, d2cur);
        dnplan.divide(normtgcur);
        let r = self.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        let v2d = r.d1;
        if self.first {
            let r = self.surf1.d2(p2d.x(), p2d.y())?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            d2u1 = r.d2u;
            d2v1 = r.d2v;
            d2uv1 = r.d2uv;
            let r = self.surf2.d2(x[3], x[4])?;
            pts2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
            d2u2 = r.d2u;
            d2v2 = r.d2v;
            d2uv2 = r.d2uv;
            temp = linear2(v2d.x(), d1u1, v2d.y(), d1v1);
            d[(1, 1)] = nplan.dot(&temp) / 2.0;
            temp.set_xyz((pts1.xyz() + pts2.xyz()) * 0.5 - ptcur.xyz());
            d[(1, 2)] = dnplan.dot(&temp) - normtgcur;
            d[(1, 3)] = nplan.dot(&d1u2) / 2.0;
            d[(1, 4)] = nplan.dot(&d1v2) / 2.0;
        } else {
            let r = self.surf1.d2(x[3], x[4])?;
            pts1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            d2u1 = r.d2u;
            d2v1 = r.d2v;
            d2uv1 = r.d2uv;
            let r = self.surf2.d2(p2d.x(), p2d.y())?;
            pts2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
            d2u2 = r.d2u;
            d2v2 = r.d2v;
            d2uv2 = r.d2uv;
            temp = linear2(v2d.x(), d1u2, v2d.y(), d1v2);
            d[(1, 1)] = nplan.dot(&temp) / 2.0;
            temp.set_xyz((pts1.xyz() + pts2.xyz()) * 0.5 - ptcur.xyz());
            d[(1, 2)] = dnplan.dot(&temp) - normtgcur;
            d[(1, 3)] = nplan.dot(&d1u1) / 2.0;
            d[(1, 4)] = nplan.dot(&d1v1) / 2.0;
        }
        f[1] =
            (nplan.x() * (pts1.x() + pts2.x()) + nplan.y() * (pts1.y() + pts2.y()) + nplan.z() * (pts1.z() + pts2.z()))
                / 2.0
                + the_d;
        let mut ns1 = d1u1.crossed(&d1v1);
        if ns1.magnitude() < 1.0e-15 {
            if self.first {
                compute_normal(&self.surf1, p2d, &mut ns1)?;
            } else {
                let p = Pnt2d::new(x[3], x[4]);
                compute_normal(&self.surf1, p, &mut ns1)?;
            }
        }
        let mut ns2 = d1u2.crossed(&d1v2);
        if ns2.magnitude() < 1.0e-15 {
            if !self.first {
                compute_normal(&self.surf2, p2d, &mut ns2)?;
            } else {
                let p = Pnt2d::new(x[3], x[4]);
                compute_normal(&self.surf2, p, &mut ns2)?;
            }
        }
        let ncrossns1 = nplan.crossed(&ns1);
        let ncrossns2 = nplan.crossed(&ns2);
        let mut norm1 = ncrossns1.magnitude();
        let mut norm2 = ncrossns2.magnitude();
        if norm1 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm1 = 1.0;
        }
        if norm2 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm2 = 1.0;
        }
        let ndotns1 = nplan.dot(&ns1);
        let ndotns2 = nplan.dot(&ns2);
        temp = linear2(ndotns1 / norm1, nplan, -1.0 / norm1, ns1);
        let mut resul1 = linear1_plus(self.ray1, temp, Vec3::from_points(&pts2, &pts1));
        temp = linear2(ndotns2 / norm2, nplan, -1.0 / norm2, ns2);
        resul1.subtract(&(temp * self.ray2));
        f[2] = resul1.x();
        f[3] = resul1.y();
        f[4] = resul1.z();
        // Derived compared to u1
        temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        resul1 = linear3_plus(
            -self.ray1 / norm1 * (grosterme * ndotns1 - nplan.dot(&temp)),
            nplan,
            self.ray1 * grosterme / norm1,
            ns1,
            -self.ray1 / norm1,
            temp,
            d1u1,
        );
        // Derived compared to v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul2 = linear3_plus(
            -self.ray1 / norm1 * (grosterme * ndotns1 - nplan.dot(&temp)),
            nplan,
            self.ray1 * grosterme / norm1,
            ns1,
            -self.ray1 / norm1,
            temp,
            d1v1,
        );
        if self.first {
            d[(2, 1)] = v2d.x() * resul1.x() + v2d.y() * resul2.x();
            d[(3, 1)] = v2d.x() * resul1.y() + v2d.y() * resul2.y();
            d[(4, 1)] = v2d.x() * resul1.z() + v2d.y() * resul2.z();
        } else {
            d[(2, 3)] = resul1.x();
            d[(3, 3)] = resul1.y();
            d[(4, 3)] = resul1.z();
            d[(2, 4)] = resul2.x();
            d[(3, 4)] = resul2.y();
            d[(4, 4)] = resul2.z();
        }
        // derived compared to w (parameter on guideline)
        // It is assumed that the raduis is constant
        grosterme = ncrossns1.dot(&dnplan.crossed(&ns1)) / norm1 / norm1;
        resul1 = linear3(
            -self.ray1 / norm1 * (grosterme * ndotns1 - dnplan.dot(&ns1)),
            nplan,
            self.ray1 * ndotns1 / norm1,
            dnplan,
            self.ray1 * grosterme / norm1,
            ns1,
        );
        grosterme = ncrossns2.dot(&dnplan.crossed(&ns2)) / norm2 / norm2;
        resul2 = linear3(
            self.ray2 / norm2 * (grosterme * ndotns2 - dnplan.dot(&ns2)),
            nplan,
            -self.ray2 * ndotns2 / norm2,
            dnplan,
            -self.ray2 * grosterme / norm2,
            ns2,
        );
        d[(2, 2)] = resul1.x() + resul2.x();
        d[(3, 2)] = resul1.y() + resul2.y();
        d[(4, 2)] = resul1.z() + resul2.z();
        // Derived compared to u2
        temp = d2u2.crossed(&d1v2).added(&d1u2.crossed(&d2uv2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul1 = linear3(
            self.ray2 / norm2 * (grosterme * ndotns2 - nplan.dot(&temp)),
            nplan,
            -self.ray2 * grosterme / norm2,
            ns2,
            self.ray2 / norm2,
            temp,
        );
        resul1.subtract(&d1u2);
        // Derived compared to v2
        temp = d2uv2.crossed(&d1v2).added(&d1u2.crossed(&d2v2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul2 = linear3(
            self.ray2 / norm2 * (grosterme * ndotns2 - nplan.dot(&temp)),
            nplan,
            -self.ray2 * grosterme / norm2,
            ns2,
            self.ray2 / norm2,
            temp,
        );
        resul2.subtract(&d1v2);
        if !self.first {
            d[(2, 1)] = v2d.x() * resul1.x() + v2d.y() * resul2.x();
            d[(3, 1)] = v2d.x() * resul1.y() + v2d.y() * resul2.y();
            d[(4, 1)] = v2d.x() * resul1.z() + v2d.y() * resul2.z();
        } else {
            d[(2, 3)] = resul1.x();
            d[(3, 3)] = resul1.y();
            d[(4, 3)] = resul1.z();
            d[(2, 4)] = resul2.x();
            d[(3, 4)] = resul2.y();
            d[(4, 4)] = resul2.z();
        }
        Ok(true)
    }

    /// `Blend_FuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        4
    }
}

crate::blend_function_set!(BlendFuncConstRadInv);
crate::blend_func_inv!(BlendFuncInv, BlendFuncConstRadInv);
