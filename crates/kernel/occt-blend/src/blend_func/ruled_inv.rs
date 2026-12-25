// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_RuledInv`. Finds the section of a ruled blend that touches a curve on one surface.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_gp::{precision, Pnt, Vec3};
use occt_math::{Matrix, Vector};

use crate::error::{Error, Result, NULL};
use crate::linear::{linear1_plus, linear2, linear2_xyz, linear3};

/// Finds the section of a ruled blend that touches a curve on one surface.
pub struct BlendFuncRuledInv {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    curv: CurveAdaptor,
    csurf: Option<Curve2dAdaptor>,
    first: bool,
    error: Option<Error>,
}

impl BlendFuncRuledInv {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: c.clone(),
            csurf: None,
            first: false,
            error: None,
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
        Ok(valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= tol && valsol[4].abs() <= tol)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.curv.d1(x[2])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let nplan = d1cur.normalized()?.xyz();
        let the_d = -(nplan.dot(ptcur.xyz()));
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
        let temp = pts2.xyz() - pts1.xyz();
        let mut ns1 = d1u1.crossed(&d1v1).xyz();
        let mut ns2 = d1u2.crossed(&d1v2).xyz();
        let norm1 = nplan.crossed(ns1).modulus();
        let norm2 = nplan.crossed(ns2).modulus();
        ns1 = linear2_xyz(nplan.dot(ns1) / norm1, nplan, -1.0 / norm1, ns1);
        ns2 = linear2_xyz(nplan.dot(ns2) / norm2, nplan, -1.0 / norm2, ns2);
        f[1] = (nplan.dot(pts1.xyz())) + the_d;
        f[2] = (nplan.dot(pts2.xyz())) + the_d;
        f[3] = temp.dot(ns1);
        f[4] = temp.dot(ns2);
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.curv.d2(x[2])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let d2cur = r.d2;
        let normtgcur = d1cur.magnitude();
        let nplan = d1cur.normalized()?;
        let mut dnplan = linear1_plus(-nplan.dot(&d2cur), nplan, d2cur);
        dnplan.divide(normtgcur);
        let r = self.csurf.as_ref().ok_or(NULL)?.d1(x[1])?;
        let p2d = r.p;
        let v2d = r.d1;
        let pts1: Pnt;
        let pts2: Pnt;
        let d1u1: Vec3;
        let d1v1: Vec3;
        let d1u2: Vec3;
        let d1v2: Vec3;
        let d2u1: Vec3;
        let d2v1: Vec3;
        let d2u2: Vec3;
        let d2v2: Vec3;
        let d2uv1: Vec3;
        let d2uv2: Vec3;
        let dpdt: Vec3;
        let p1p2: Vec3;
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
            dpdt = linear2(v2d.x(), d1u1, v2d.y(), d1v1);
            p1p2 = Vec3::from_points(&pts1, &pts2);
            d[(1, 1)] = dpdt.dot(&nplan);
            d[(1, 2)] = dnplan.xyz().dot(pts1.xyz() - ptcur.xyz()) - normtgcur;
            d[(1, 3)] = 0.0;
            d[(1, 4)] = 0.0;
            d[(2, 1)] = 0.0;
            d[(2, 2)] = dnplan.xyz().dot(pts2.xyz() - ptcur.xyz()) - normtgcur;
            d[(2, 3)] = d1u2.dot(&nplan);
            d[(2, 4)] = d1v2.dot(&nplan);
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
            dpdt = linear2(v2d.x(), d1u2, v2d.y(), d1v2);
            p1p2 = Vec3::from_points(&pts1, &pts2);
            d[(1, 1)] = 0.0;
            d[(1, 2)] = dnplan.xyz().dot(pts1.xyz() - ptcur.xyz()) - normtgcur;
            d[(1, 3)] = d1u1.dot(&nplan);
            d[(1, 4)] = d1v1.dot(&nplan);
            d[(2, 1)] = dpdt.dot(&nplan);
            d[(2, 2)] = dnplan.xyz().dot(pts2.xyz() - ptcur.xyz()) - normtgcur;
            d[(2, 3)] = 0.0;
            d[(2, 4)] = 0.0;
        }
        let ns1 = d1u1.crossed(&d1v1);
        let ns2 = d1u2.crossed(&d1v2);
        let ncrossns1 = nplan.crossed(&ns1);
        let ncrossns2 = nplan.crossed(&ns2);
        let norm1 = ncrossns1.magnitude();
        let norm2 = ncrossns2.magnitude();
        let ndotns1 = nplan.dot(&ns1);
        let ndotns2 = nplan.dot(&ns2);
        let nor1 = linear2(ndotns1 / norm1, nplan, -1.0 / norm1, ns1);
        let nor2 = linear2(ndotns2 / norm2, nplan, -1.0 / norm2, ns2);
        if self.first {
            d[(3, 3)] = d1u2.dot(&nor1);
            d[(3, 4)] = d1v2.dot(&nor1);
            d[(4, 1)] = -(dpdt.dot(&nor2));
        } else {
            d[(3, 1)] = dpdt.dot(&nor1);
            d[(4, 3)] = -(d1u1.dot(&nor2));
            d[(4, 4)] = -(d1v1.dot(&nor2));
        }
        // Derivee de nor1 par rapport a u1
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul1 = linear3(
            -(grosterme * ndotns1 - nplan.dot(&temp)) / norm1,
            nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        // Derivee par rapport a v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul2 = linear3(
            -(grosterme * ndotns1 - nplan.dot(&temp)) / norm1,
            nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        if self.first {
            resul1 = linear2(v2d.x(), resul1, v2d.y(), resul2);
            d[(3, 1)] = p1p2.dot(&resul1) - (dpdt.dot(&nor1));
        } else {
            d[(3, 3)] = -(d1u1.dot(&nor1)) + p1p2.dot(&resul1);
            d[(3, 4)] = -(d1v1.dot(&nor1)) + p1p2.dot(&resul2);
        }
        // Derivee de nor2 par rapport a u2
        temp = d2u2.crossed(&d1v2).added(&d1u2.crossed(&d2uv2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul1 = linear3(
            -(grosterme * ndotns2 - nplan.dot(&temp)) / norm2,
            nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        // Derivee par rapport a v2
        temp = d2uv2.crossed(&d1v2).added(&d1u2.crossed(&d2v2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul2 = linear3(
            -(grosterme * ndotns2 - nplan.dot(&temp)) / norm2,
            nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        if self.first {
            d[(4, 3)] = d1u2.dot(&nor2) + p1p2.dot(&resul1);
            d[(4, 4)] = d1v2.dot(&nor2) + p1p2.dot(&resul2);
        } else {
            resul1 = linear2(v2d.x(), resul1, v2d.y(), resul2);
            d[(4, 1)] = p1p2.dot(&resul1) + dpdt.dot(&nor2);
        }
        // derivee par rapport a w (parametre sur ligne guide)
        grosterme = ncrossns1.dot(&dnplan.crossed(&ns1)) / norm1 / norm1;
        resul1 = linear3(
            -(grosterme * ndotns1 - dnplan.dot(&ns1)) / norm1,
            nplan,
            ndotns1 / norm1,
            dnplan,
            grosterme / norm1,
            ns1,
        );
        grosterme = ncrossns2.dot(&dnplan.crossed(&ns2)) / norm2 / norm2;
        resul2 = linear3(
            -(grosterme * ndotns2 - dnplan.dot(&ns2)) / norm2,
            nplan,
            ndotns2 / norm2,
            dnplan,
            grosterme / norm2,
            ns2,
        );
        d[(3, 2)] = p1p2.dot(&resul1);
        d[(4, 2)] = p1p2.dot(&resul2);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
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
        let pts1: Pnt;
        let pts2: Pnt;
        let d1u1: Vec3;
        let d1v1: Vec3;
        let d1u2: Vec3;
        let d1v2: Vec3;
        let d2u1: Vec3;
        let d2v1: Vec3;
        let d2u2: Vec3;
        let d2v2: Vec3;
        let d2uv1: Vec3;
        let d2uv2: Vec3;
        let dpdt: Vec3;
        let p1p2: Vec3;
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
            dpdt = linear2(v2d.x(), d1u1, v2d.y(), d1v1);
            p1p2 = Vec3::from_points(&pts1, &pts2);
            d[(1, 1)] = dpdt.dot(&nplan);
            d[(1, 2)] = dnplan.xyz().dot(pts1.xyz() - ptcur.xyz()) - normtgcur;
            d[(1, 3)] = 0.0;
            d[(1, 4)] = 0.0;
            d[(2, 1)] = 0.0;
            d[(2, 2)] = dnplan.xyz().dot(pts2.xyz() - ptcur.xyz()) - normtgcur;
            d[(2, 3)] = d1u2.dot(&nplan);
            d[(2, 4)] = d1v2.dot(&nplan);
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
            dpdt = linear2(v2d.x(), d1u2, v2d.y(), d1v2);
            p1p2 = Vec3::from_points(&pts1, &pts2);
            d[(1, 1)] = 0.0;
            d[(1, 2)] = dnplan.xyz().dot(pts1.xyz() - ptcur.xyz()) - normtgcur;
            d[(1, 3)] = d1u1.dot(&nplan);
            d[(1, 4)] = d1v1.dot(&nplan);
            d[(2, 1)] = dpdt.dot(&nplan);
            d[(2, 2)] = dnplan.xyz().dot(pts2.xyz() - ptcur.xyz()) - normtgcur;
            d[(2, 3)] = 0.0;
            d[(2, 4)] = 0.0;
        }
        let ns1 = d1u1.crossed(&d1v1);
        let ns2 = d1u2.crossed(&d1v2);
        let ncrossns1 = nplan.crossed(&ns1);
        let ncrossns2 = nplan.crossed(&ns2);
        let norm1 = ncrossns1.magnitude();
        let norm2 = ncrossns2.magnitude();
        let ndotns1 = nplan.dot(&ns1);
        let ndotns2 = nplan.dot(&ns2);
        let nor1 = linear2(ndotns1 / norm1, nplan, -1.0 / norm1, ns1);
        let nor2 = linear2(ndotns2 / norm2, nplan, -1.0 / norm2, ns2);
        f[1] = (nplan.dot(&Vec3::from_xyz(pts1.xyz()))) + the_d;
        f[2] = (nplan.dot(&Vec3::from_xyz(pts2.xyz()))) + the_d;
        f[3] = p1p2.dot(&nor1);
        f[4] = p1p2.dot(&nor2);
        if self.first {
            d[(3, 3)] = d1u2.dot(&nor1);
            d[(3, 4)] = d1v2.dot(&nor1);
            d[(4, 1)] = -(dpdt.dot(&nor2));
        } else {
            d[(3, 1)] = dpdt.dot(&nor1);
            d[(4, 3)] = -(d1u1.dot(&nor2));
            d[(4, 4)] = -(d1v1.dot(&nor2));
        }
        // Derivee de nor1 par rapport a u1
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul1 = linear3(
            -(grosterme * ndotns1 - nplan.dot(&temp)) / norm1,
            nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        // Derivee par rapport a v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns1.dot(&nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul2 = linear3(
            -(grosterme * ndotns1 - nplan.dot(&temp)) / norm1,
            nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        if self.first {
            resul1 = linear2(v2d.x(), resul1, v2d.y(), resul2);
            d[(3, 1)] = p1p2.dot(&resul1) - (dpdt.dot(&nor1));
        } else {
            d[(3, 3)] = -(d1u1.dot(&nor1)) + p1p2.dot(&resul1);
            d[(3, 4)] = -(d1v1.dot(&nor1)) + p1p2.dot(&resul2);
        }
        // Derivee de nor2 par rapport a u2
        temp = d2u2.crossed(&d1v2).added(&d1u2.crossed(&d2uv2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul1 = linear3(
            -(grosterme * ndotns2 - nplan.dot(&temp)) / norm2,
            nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        // Derivee par rapport a v2
        temp = d2uv2.crossed(&d1v2).added(&d1u2.crossed(&d2v2));
        grosterme = ncrossns2.dot(&nplan.crossed(&temp)) / norm2 / norm2;
        resul2 = linear3(
            -(grosterme * ndotns2 - nplan.dot(&temp)) / norm2,
            nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        if self.first {
            d[(4, 3)] = d1u2.dot(&nor2) + p1p2.dot(&resul1);
            d[(4, 4)] = d1v2.dot(&nor2) + p1p2.dot(&resul2);
        } else {
            resul1 = linear2(v2d.x(), resul1, v2d.y(), resul2);
            d[(4, 1)] = p1p2.dot(&resul1) + dpdt.dot(&nor2);
        }
        // derivee par rapport a w (parametre sur ligne guide)
        grosterme = ncrossns1.dot(&dnplan.crossed(&ns1)) / norm1 / norm1;
        resul1 = linear3(
            -(grosterme * ndotns1 - dnplan.dot(&ns1)) / norm1,
            nplan,
            ndotns1 / norm1,
            dnplan,
            grosterme / norm1,
            ns1,
        );
        grosterme = ncrossns2.dot(&dnplan.crossed(&ns2)) / norm2 / norm2;
        resul2 = linear3(
            -(grosterme * ndotns2 - dnplan.dot(&ns2)) / norm2,
            nplan,
            ndotns2 / norm2,
            dnplan,
            grosterme / norm2,
            ns2,
        );
        d[(3, 2)] = p1p2.dot(&resul1);
        d[(4, 2)] = p1p2.dot(&resul2);
        Ok(true)
    }

    /// `Blend_FuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        4
    }
}

crate::blend_function_set!(BlendFuncRuledInv);
crate::blend_func_inv!(BlendFuncInv, BlendFuncRuledInv);
