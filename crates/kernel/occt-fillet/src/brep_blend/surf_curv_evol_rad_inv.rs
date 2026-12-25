// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_SurfCurvEvolRadInv`. Finds the section of a rolling ball of variable radius that touches a surface and goes through a restriction.

use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{linear1_plus, linear2, linear2_plus, std_min};
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::Vec3;
use occt_math::{Matrix, Vector};

/// Finds the section of a rolling ball of variable radius that touches a surface and goes through a restriction.
pub struct SurfCurvEvolRadInv {
    surf: SurfaceAdaptor,
    curv: CurveAdaptor,
    guide: CurveAdaptor,
    rst: Option<Curve2dAdaptor>,
    ray: f64,
    choix: i32,
    tevol: LawFunc,
    sg1: f64,
    error: Option<Error>,
}

impl SurfCurvEvolRadInv {
    pub fn new(s: SurfaceAdaptor, c: CurveAdaptor, cg: CurveAdaptor, evol: LawFunc) -> Self {
        Self {
            surf: s.clone(),
            curv: c.clone(),
            guide: cg.clone(),
            rst: None,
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

    /// `Blend_SurfCurvFuncInv::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        3
    }

    pub fn nb_equations(&self) -> i32 {
        3
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let mut d1gui = Vec3::new(0.0, 0.0, 0.0);
        let r = self.guide.d1(x[1])?;
        let mut ptgui = r.p;
        d1gui = r.d1;
        self.ray = self.sg1 * self.tevol.value(x[1])?;
        let mut nplan = d1gui.normalized()?;
        //  double theD = -(nplan.XYZ().Dot(ptgui.XYZ()));
        let mut nplan_xyz = nplan.xyz();
        let mut ptgui_xyz = ptgui.xyz();
        let mut the_d = nplan_xyz.dot(ptgui_xyz);
        the_d = the_d * (-1.0);
        let mut ptcur = self.curv.value(x[2])?;
        f[1] = nplan.xyz().dot(ptcur.xyz()) + the_d;
        let mut p2drst = self.rst.as_ref().ok_or(NULL)?.value(x[3])?;
        let r = self.surf.d1(p2drst.x(), p2drst.y())?;
        let mut pts = r.p;
        let mut du = r.d1u;
        let mut dv = r.d1v;
        f[2] = nplan.xyz().dot(pts.xyz()) + the_d;
        let mut ns = du.crossed(&dv);
        let mut norm = nplan.crossed(&ns).magnitude();
        let mut unsurnorm = 1.0 / norm;
        ns = linear2(nplan.dot(&ns), nplan, -1.0, ns);
        ns.multiply(unsurnorm);
        let mut ref_ = Vec3::from_points(&ptcur, &pts);
        ref_ = linear1_plus(self.ray, ns, ref_);
        f[3] = ref_.square_magnitude() - self.ray * self.ray;
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.guide.d2(x[1])?;
        let mut ptgui = r.p;
        let mut d1gui = r.d1;
        let mut d2gui = r.d2;
        let mut normd1gui = d1gui.magnitude();
        let mut dray: f64;
        let mut unsurnormd1gui = 1.0 / normd1gui;
        (self.ray, dray) = self.tevol.d1(x[1])?;
        self.ray = self.sg1 * self.ray;
        dray = self.sg1 * dray;
        let mut nplan = d1gui.multiplied(unsurnormd1gui);
        let mut dnplan = linear1_plus(-nplan.dot(&d2gui), nplan, d2gui);
        dnplan.multiply(unsurnormd1gui);
        let mut dthe_d = -nplan.xyz().dot(d1gui.xyz()) - dnplan.xyz().dot(ptgui.xyz());
        let r = self.curv.d1(x[2])?;
        let mut ptcur = r.p;
        let mut d1cur = r.d1;
        d[(1, 1)] = dnplan.xyz().dot(ptcur.xyz()) + dthe_d;
        d[(1, 2)] = nplan.xyz().dot(d1cur.xyz());
        d[(1, 3)] = 0.0;
        let r = self.rst.as_ref().ok_or(NULL)?.d1(x[3])?;
        let mut p2drst = r.p;
        let mut d1rst = r.d1;
        let r = self.surf.d2(p2drst.x(), p2drst.y())?;
        let mut pts = r.p;
        let mut d1u = r.d1u;
        let mut d1v = r.d1v;
        let mut d2u = r.d2u;
        let mut d2v = r.d2v;
        let mut duv = r.d2uv;
        d[(2, 1)] = dnplan.xyz().dot(pts.xyz()) + dthe_d;
        d[(2, 2)] = 0.0;
        let mut dwrstpts = linear2(d1rst.x(), d1u, d1rst.y(), d1v);
        d[(2, 3)] = nplan.xyz().dot(dwrstpts.xyz());
        let mut nsurf = d1u.crossed(&d1v);
        let mut dunsurf = d2u.crossed(&d1v).added(&d1u.crossed(&duv));
        let mut dvnsurf = d1u.crossed(&d2v).added(&duv.crossed(&d1v));
        let mut dwrstnsurf = linear2(d1rst.x(), dunsurf, d1rst.y(), dvnsurf);
        let mut nplancrosnsurf = nplan.crossed(&nsurf);
        let mut dwguinplancrosnsurf = dnplan.crossed(&nsurf);
        let mut dwrstnplancrosnsurf = nplan.crossed(&dwrstnsurf);
        let mut norm2 = nplancrosnsurf.square_magnitude();
        let mut norm = norm2.sqrt();
        let mut unsurnorm = 1.0 / norm;
        let mut raysurnorm = self.ray * unsurnorm;
        let mut unsurnorm2 = unsurnorm * unsurnorm;
        let mut raysurnorm2 = self.ray * unsurnorm2;
        let mut dwguinorm = unsurnorm * nplancrosnsurf.dot(&dwguinplancrosnsurf);
        let mut dwrstnorm = unsurnorm * nplancrosnsurf.dot(&dwrstnplancrosnsurf);
        let mut nplandotnsurf = nplan.dot(&nsurf);
        let mut dwguinplandotnsurf = dnplan.dot(&nsurf);
        let mut dwrstnplandotnsurf = nplan.dot(&dwrstnsurf);
        let mut temp = linear2(nplandotnsurf, nplan, -1.0, nsurf);
        let mut dwguitemp = linear2(nplandotnsurf, dnplan, dwguinplandotnsurf, nplan);
        let mut dwrsttemp = linear2(dwrstnplandotnsurf, nplan, -1.0, dwrstnsurf);
        let mut corde = Vec3::from_points(&ptcur, &pts);
        let mut ref_ = linear1_plus(raysurnorm, temp, corde);
        let mut dwguiref = linear2(raysurnorm, dwguitemp, -raysurnorm2 * dwguinorm, temp);
        dwguiref = linear2(1.0, dwguiref, dray * unsurnorm, temp);
        let mut dwrstref = linear2_plus(raysurnorm, dwrsttemp, -raysurnorm2 * dwrstnorm, temp, dwrstpts);
        ref_ += ref_;
        d[(3, 1)] = ref_.dot(&dwguiref) - 2.0 * dray * self.ray;
        d[(3, 2)] = -ref_.dot(&d1cur);
        d[(3, 3)] = ref_.dot(&dwrstref);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let mut d1gui = Vec3::new(0.0, 0.0, 0.0);
        let mut d2gui = Vec3::new(0.0, 0.0, 0.0);
        let r = self.guide.d2(x[1])?;
        let mut ptgui = r.p;
        d1gui = r.d1;
        d2gui = r.d2;
        let mut dray: f64;
        (self.ray, dray) = self.tevol.d1(x[1])?;
        self.ray = self.sg1 * self.ray;
        dray = self.sg1 * dray;
        let mut normd1gui = d1gui.magnitude();
        let mut unsurnormd1gui = 1.0 / normd1gui;
        let mut nplan = d1gui.multiplied(unsurnormd1gui);
        //  double theD = -(nplan.XYZ().Dot(ptgui.XYZ()));
        let mut nplan_xyz = nplan.xyz();
        let mut ptcur_xyz = ptgui.xyz();
        let mut the_d = nplan_xyz.dot(ptcur_xyz);
        the_d = the_d * (-1.0);
        let mut dnplan = linear1_plus(-nplan.dot(&d2gui), nplan, d2gui);
        dnplan.multiply(unsurnormd1gui);
        let mut dthe_d = -nplan.xyz().dot(d1gui.xyz()) - dnplan.xyz().dot(ptgui.xyz());
        let r = self.curv.d1(x[2])?;
        let mut ptcur = r.p;
        let mut d1cur = r.d1;
        f[1] = nplan.xyz().dot(ptcur.xyz()) + the_d;
        d[(1, 1)] = dnplan.xyz().dot(ptcur.xyz()) + dthe_d;
        d[(1, 2)] = nplan.xyz().dot(d1cur.xyz());
        d[(1, 3)] = 0.0;
        let r = self.rst.as_ref().ok_or(NULL)?.d1(x[3])?;
        let mut p2drst = r.p;
        let mut d1rst = r.d1;
        let r = self.surf.d2(p2drst.x(), p2drst.y())?;
        let mut pts = r.p;
        let mut d1u = r.d1u;
        let mut d1v = r.d1v;
        let mut d2u = r.d2u;
        let mut d2v = r.d2v;
        let mut duv = r.d2uv;
        f[2] = nplan.xyz().dot(pts.xyz()) + the_d;
        d[(2, 1)] = dnplan.xyz().dot(pts.xyz()) + dthe_d;
        d[(2, 2)] = 0.0;
        let mut dwrstpts = linear2(d1rst.x(), d1u, d1rst.y(), d1v);
        d[(2, 3)] = nplan.xyz().dot(dwrstpts.xyz());
        let mut nsurf = d1u.crossed(&d1v);
        let mut dunsurf = d2u.crossed(&d1v).added(&d1u.crossed(&duv));
        let mut dvnsurf = d1u.crossed(&d2v).added(&duv.crossed(&d1v));
        let mut dwrstnsurf = linear2(d1rst.x(), dunsurf, d1rst.y(), dvnsurf);
        let mut nplancrosnsurf = nplan.crossed(&nsurf);
        let mut dwguinplancrosnsurf = dnplan.crossed(&nsurf);
        let mut dwrstnplancrosnsurf = nplan.crossed(&dwrstnsurf);
        let mut norm2 = nplancrosnsurf.square_magnitude();
        let mut norm = norm2.sqrt();
        let mut unsurnorm = 1.0 / norm;
        let mut raysurnorm = self.ray * unsurnorm;
        let mut unsurnorm2 = unsurnorm * unsurnorm;
        let mut raysurnorm2 = self.ray * unsurnorm2;
        let mut dwguinorm = unsurnorm * nplancrosnsurf.dot(&dwguinplancrosnsurf);
        let mut dwrstnorm = unsurnorm * nplancrosnsurf.dot(&dwrstnplancrosnsurf);
        let mut nplandotnsurf = nplan.dot(&nsurf);
        let mut dwguinplandotnsurf = dnplan.dot(&nsurf);
        let mut dwrstnplandotnsurf = nplan.dot(&dwrstnsurf);
        let mut temp = linear2(nplandotnsurf, nplan, -1.0, nsurf);
        let mut dwguitemp = linear2(nplandotnsurf, dnplan, dwguinplandotnsurf, nplan);
        let mut dwrsttemp = linear2(dwrstnplandotnsurf, nplan, -1.0, dwrstnsurf);
        let mut corde = Vec3::from_points(&ptcur, &pts);
        let mut ref_ = linear1_plus(raysurnorm, temp, corde);
        f[3] = ref_.square_magnitude() - self.ray * self.ray;
        let mut dwguiref = linear2(raysurnorm, dwguitemp, -raysurnorm2 * dwguinorm, temp);
        dwguiref = linear2(1.0, dwguiref, dray * unsurnorm, temp);
        let mut dwrstref = linear2_plus(raysurnorm, dwrsttemp, -raysurnorm2 * dwrstnorm, temp, dwrstpts);
        ref_ += ref_;
        d[(3, 1)] = ref_.dot(&dwguiref) - 2.0 * dray * self.ray;
        d[(3, 2)] = -ref_.dot(&d1cur);
        d[(3, 3)] = ref_.dot(&dwrstref);
        Ok(true)
    }

    pub fn set_curve(&mut self, rst: &Curve2dAdaptor) -> Result<()> {
        self.rst = Some(rst.clone());
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.guide.resolution(tol)?;
        tolerance[2] = self.curv.resolution(tol)?;
        let mut ru = self.surf.u_resolution(tol)?;
        let mut rv = self.surf.v_resolution(tol)?;
        tolerance[3] = self.rst.as_ref().ok_or(NULL)?.resolution(std_min(ru, rv));
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.guide.first_parameter();
        sup_bound[1] = self.guide.last_parameter();
        inf_bound[2] = self.curv.first_parameter();
        sup_bound[2] = self.curv.last_parameter();
        inf_bound[3] = self.rst.as_ref().ok_or(NULL)?.first_parameter();
        sup_bound[3] = self.rst.as_ref().ok_or(NULL)?.last_parameter();
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 3);
        self.value(sol, &mut valsol)?;
        Ok(valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= 2.0 * tol * self.ray.abs())
    }
}

occt_blend::blend_function_set!(SurfCurvEvolRadInv);
occt_blend::blend_func_inv!(BlendSurfCurvFuncInv, SurfCurvEvolRadInv);
