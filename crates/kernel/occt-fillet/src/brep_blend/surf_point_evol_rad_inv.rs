// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_SurfPointEvolRadInv`. Finds the section of a rolling ball of variable radius that goes through a point and touches a surface.

use occt_blend::error::{Error, Result};
use occt_blend::linear::{linear1_plus, linear1_plus_xyz, linear2, linear2_plus, linear2_xyz};
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::{Pnt, Vec3};
use occt_math::{Matrix, Vector};

/// Finds the section of a rolling ball of variable radius that goes through a point and touches a surface.
pub struct SurfPointEvolRadInv {
    surf: SurfaceAdaptor,
    curv: CurveAdaptor,
    point: Pnt,
    ray: f64,
    choix: i32,
    tevol: LawFunc,
    sg1: f64,
    error: Option<Error>,
}

impl SurfPointEvolRadInv {
    pub fn new(s: SurfaceAdaptor, c: CurveAdaptor, evol: LawFunc) -> Self {
        Self {
            surf: s.clone(),
            curv: c.clone(),
            point: Pnt::default(),
            ray: 0.0,
            choix: 0,
            tevol: evol.clone(),
            sg1: 0.0,
            error: None,
        }
    }

    pub fn set_choix(&mut self, choix: i32) {
        self.choix = choix;
        match self.choix {
            1 | 2 => {
                self.sg1 = -1.0;
            }
            3 | 4 => {
                self.sg1 = 1.0;
            }
            _ => {
                self.sg1 = -1.0;
            }
        }
    }

    /// `Blend_SurfPointFuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        3
    }

    pub fn nb_equations(&self) -> i32 {
        3
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.curv.d1(x[1])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        self.ray = self.sg1 * self.tevol.value(x[1])?;
        let nplan = d1cur.normalized()?.xyz();
        let the_d = -(nplan.dot(ptcur.xyz()));
        let r = self.surf.d1(x[2], x[3])?;
        let pts = r.p;
        let d1u = r.d1u;
        let d1v = r.d1v;
        f[1] = nplan.dot(self.point.xyz()) + the_d;
        f[2] = nplan.dot(pts.xyz()) + the_d;
        let mut ns = d1u.crossed(&d1v).xyz();
        let norm = nplan.crossed(ns).modulus();
        let unsurnorm = 1.0 / norm;
        ns = linear2_xyz(nplan.dot(ns), nplan, -1.0, ns);
        ns.multiply(unsurnorm);
        let mut ref_ = pts.xyz() - self.point.xyz();
        ref_ = linear1_plus_xyz(self.ray, ns, ref_);
        f[3] = ref_.square_modulus() - self.ray * self.ray;
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let mut dray: f64;
        let r = self.curv.d2(x[1])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let d2cur = r.d2;
        (self.ray, dray) = self.tevol.d1(x[1])?;
        self.ray = self.sg1 * self.ray;
        dray = self.sg1 * dray;
        let normd1cur = d1cur.magnitude();
        let unsurnormd1cur = 1.0 / normd1cur;
        let nplan = d1cur * unsurnormd1cur;
        let mut dnplan = linear1_plus(-nplan.dot(&d2cur), nplan, d2cur);
        dnplan.multiply(unsurnormd1cur);
        let dthe_d = -nplan.xyz().dot(d1cur.xyz()) - dnplan.xyz().dot(ptcur.xyz());
        d[(1, 1)] = dnplan.xyz().dot(self.point.xyz()) + dthe_d;
        d[(1, 3)] = 0.0;
        d[(1, 2)] = d[(1, 3)];
        let r = self.surf.d2(x[2], x[3])?;
        let pts = r.p;
        let d1u = r.d1u;
        let d1v = r.d1v;
        let d2u = r.d2u;
        let d2v = r.d2v;
        let duv = r.d2uv;
        d[(2, 1)] = dnplan.xyz().dot(pts.xyz()) + dthe_d;
        d[(2, 2)] = nplan.dot(&d1u);
        d[(2, 3)] = nplan.dot(&d1v);
        let nsurf = d1u.crossed(&d1v);
        let dunsurf = d2u.crossed(&d1v).added(&d1u.crossed(&duv));
        let dvnsurf = d1u.crossed(&d2v).added(&duv.crossed(&d1v));
        let nplancrosnsurf = nplan.crossed(&nsurf);
        let dwnplancrosnsurf = dnplan.crossed(&nsurf);
        let dunplancrosnsurf = nplan.crossed(&dunsurf);
        let dvnplancrosnsurf = nplan.crossed(&dvnsurf);
        let norm2 = nplancrosnsurf.square_magnitude();
        let norm = norm2.sqrt();
        let unsurnorm = 1.0 / norm;
        let raysurnorm = self.ray * unsurnorm;
        let unsurnorm2 = unsurnorm * unsurnorm;
        let raysurnorm2 = self.ray * unsurnorm2;
        let dwnorm = unsurnorm * nplancrosnsurf.dot(&dwnplancrosnsurf);
        let dunorm = unsurnorm * nplancrosnsurf.dot(&dunplancrosnsurf);
        let dvnorm = unsurnorm * nplancrosnsurf.dot(&dvnplancrosnsurf);
        let nplandotnsurf = nplan.dot(&nsurf);
        let dwnplandotnsurf = dnplan.dot(&nsurf);
        let dunplandotnsurf = nplan.dot(&dunsurf);
        let dvnplandotnsurf = nplan.dot(&dvnsurf);
        let temp = linear2(nplandotnsurf, nplan, -1.0, nsurf);
        let dwtemp = linear2(nplandotnsurf, dnplan, dwnplandotnsurf, nplan);
        let dutemp = linear2(dunplandotnsurf, nplan, -1.0, dunsurf);
        let dvtemp = linear2(dvnplandotnsurf, nplan, -1.0, dvnsurf);
        let corde = Vec3::from_points(&self.point, &pts);
        let mut ref_ = linear1_plus(raysurnorm, temp, corde);
        let mut dwref = linear2(raysurnorm, dwtemp, -raysurnorm2 * dwnorm, temp);
        dwref = linear2(1.0, dwref, dray * unsurnorm, temp);
        let duref = linear2_plus(raysurnorm, dutemp, -raysurnorm2 * dunorm, temp, d1u);
        let dvref = linear2_plus(raysurnorm, dvtemp, -raysurnorm2 * dvnorm, temp, d1v);
        ref_ += ref_;
        d[(3, 1)] = ref_.dot(&dwref) - 2.0 * dray * self.ray;
        d[(3, 2)] = ref_.dot(&duref);
        d[(3, 3)] = ref_.dot(&dvref);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let mut dray: f64;
        let r = self.curv.d2(x[1])?;
        let ptcur = r.p;
        let d1cur = r.d1;
        let d2cur = r.d2;
        (self.ray, dray) = self.tevol.d1(x[1])?;
        self.ray = self.sg1 * self.ray;
        dray = self.sg1 * dray;
        let r = self.surf.d2(x[2], x[3])?;
        let pts = r.p;
        let d1u = r.d1u;
        let d1v = r.d1v;
        let d2u = r.d2u;
        let d2v = r.d2v;
        let duv = r.d2uv;
        let normd1cur = d1cur.magnitude();
        let unsurnormd1cur = 1.0 / normd1cur;
        let nplan = d1cur * unsurnormd1cur;
        let the_d = -(nplan.xyz().dot(ptcur.xyz()));
        f[1] = nplan.xyz().dot(self.point.xyz()) + the_d;
        f[2] = nplan.xyz().dot(pts.xyz()) + the_d;
        let mut dnplan = linear1_plus(-nplan.dot(&d2cur), nplan, d2cur);
        dnplan.multiply(unsurnormd1cur);
        let dthe_d = -nplan.xyz().dot(d1cur.xyz()) - dnplan.xyz().dot(ptcur.xyz());
        d[(1, 1)] = dnplan.xyz().dot(self.point.xyz()) + dthe_d;
        d[(1, 3)] = 0.0;
        d[(1, 2)] = d[(1, 3)];
        d[(2, 1)] = dnplan.xyz().dot(pts.xyz()) + dthe_d;
        d[(2, 2)] = nplan.dot(&d1u);
        d[(2, 3)] = nplan.dot(&d1v);
        let nsurf = d1u.crossed(&d1v);
        let dunsurf = d2u.crossed(&d1v).added(&d1u.crossed(&duv));
        let dvnsurf = d1u.crossed(&d2v).added(&duv.crossed(&d1v));
        let nplancrosnsurf = nplan.crossed(&nsurf);
        let dwnplancrosnsurf = dnplan.crossed(&nsurf);
        let dunplancrosnsurf = nplan.crossed(&dunsurf);
        let dvnplancrosnsurf = nplan.crossed(&dvnsurf);
        let norm2 = nplancrosnsurf.square_magnitude();
        let norm = norm2.sqrt();
        let unsurnorm = 1.0 / norm;
        let raysurnorm = self.ray * unsurnorm;
        let unsurnorm2 = unsurnorm * unsurnorm;
        let raysurnorm2 = self.ray * unsurnorm2;
        let dwnorm = unsurnorm * nplancrosnsurf.dot(&dwnplancrosnsurf);
        let dunorm = unsurnorm * nplancrosnsurf.dot(&dunplancrosnsurf);
        let dvnorm = unsurnorm * nplancrosnsurf.dot(&dvnplancrosnsurf);
        let nplandotnsurf = nplan.dot(&nsurf);
        let dwnplandotnsurf = dnplan.dot(&nsurf);
        let dunplandotnsurf = nplan.dot(&dunsurf);
        let dvnplandotnsurf = nplan.dot(&dvnsurf);
        let temp = linear2(nplandotnsurf, nplan, -1.0, nsurf);
        let dwtemp = linear2(nplandotnsurf, dnplan, dwnplandotnsurf, nplan);
        let dutemp = linear2(dunplandotnsurf, nplan, -1.0, dunsurf);
        let dvtemp = linear2(dvnplandotnsurf, nplan, -1.0, dvnsurf);
        let corde = Vec3::from_points(&self.point, &pts);
        let mut ref_ = linear1_plus(raysurnorm, temp, corde);
        f[3] = ref_.square_magnitude() - self.ray * self.ray;
        let mut dwref = linear2(raysurnorm, dwtemp, -raysurnorm2 * dwnorm, temp);
        dwref = linear2(1.0, dwref, dray * unsurnorm, temp);
        let duref = linear2_plus(raysurnorm, dutemp, -raysurnorm2 * dunorm, temp, d1u);
        let dvref = linear2_plus(raysurnorm, dvtemp, -raysurnorm2 * dvnorm, temp, d1v);
        ref_ += ref_;
        d[(3, 1)] = ref_.dot(&dwref) - 2.0 * dray * self.ray;
        d[(3, 2)] = ref_.dot(&duref);
        d[(3, 3)] = ref_.dot(&dvref);
        Ok(true)
    }

    pub fn set_point(&mut self, p: Pnt) -> Result<()> {
        self.point = p;
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.curv.resolution(tol)?;
        tolerance[2] = self.surf.u_resolution(tol)?;
        tolerance[3] = self.surf.v_resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.curv.first_parameter();
        sup_bound[1] = self.curv.last_parameter();
        inf_bound[2] = self.surf.first_u_parameter();
        sup_bound[2] = self.surf.last_u_parameter();
        inf_bound[3] = self.surf.first_v_parameter();
        sup_bound[3] = self.surf.last_v_parameter();
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 3);
        self.value(sol, &mut valsol)?;
        Ok(valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= 2.0 * tol * self.ray.abs())
    }
}

occt_blend::blend_function_set!(SurfPointEvolRadInv);
occt_blend::blend_func_inv!(BlendSurfPointFuncInv, SurfPointEvolRadInv);
