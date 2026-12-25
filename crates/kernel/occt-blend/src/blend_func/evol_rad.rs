// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_EvolRad`. A rolling ball of variable radius between two surfaces.

use std::f64::consts::PI;

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_convert::ParameterisationType;
use occt_geom::Shape as GeomAbsShape;
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::{elclib, precision, Ax2, Circ, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Svd, Vector};

use crate::blend::BlendPoint;
use crate::blend_func::{
    compute_d_normal, compute_normal, geom_fill_circle, get_minimal_weights, get_shape, merge_intervals, next_shape,
    BlendFuncTensor, SectionShape,
};
use crate::error::{Error, Result};
use crate::linear::{copy_into, linear1_plus, linear2, linear2_plus, linear3, std_min};

/// A rolling ball of variable radius between two surfaces.
pub struct BlendFuncEvolRad {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    curv: CurveAdaptor,
    tcurv: CurveAdaptor,
    fevol: LawFunc,
    tevol: LawFunc,
    pts1: Pnt,
    pts2: Pnt,
    istangent: bool,
    tg1: Vec3,
    tg12d: Vec2d,
    tg2: Vec3,
    tg22d: Vec2d,
    param: f64,
    sg1: f64,
    sg2: f64,
    ray: f64,
    dray: f64,
    d2ray: f64,
    choix: i32,
    my_x_order: i32,
    my_t_order: i32,
    xval: Vector,
    tval: f64,
    d1u1: Vec3,
    d1u2: Vec3,
    d1v1: Vec3,
    d1v2: Vec3,
    d2u1: Vec3,
    d2v1: Vec3,
    d2uv1: Vec3,
    d2u2: Vec3,
    d2v2: Vec3,
    d2uv2: Vec3,
    dn1w: Vec3,
    dn2w: Vec3,
    d2n1w: Vec3,
    d2n2w: Vec3,
    nplan: Vec3,
    nsurf1: Vec3,
    nsurf2: Vec3,
    dns1u1: Vec3,
    dns1u2: Vec3,
    dns1v1: Vec3,
    dns1v2: Vec3,
    dnplan: Vec3,
    d2nplan: Vec3,
    dnsurf1: Vec3,
    dnsurf2: Vec3,
    dndu1: Vec3,
    dndu2: Vec3,
    dndv1: Vec3,
    dndv2: Vec3,
    d2ndu1: Vec3,
    d2ndu2: Vec3,
    d2ndv1: Vec3,
    d2ndv2: Vec3,
    d2nduv1: Vec3,
    d2nduv2: Vec3,
    d2ndtu1: Vec3,
    d2ndtu2: Vec3,
    d2ndtv1: Vec3,
    d2ndtv2: Vec3,
    e: Vector,
    dedx: Matrix,
    dedt: Vector,
    d2edx2: BlendFuncTensor,
    d2edxdt: Matrix,
    d2edt2: Vector,
    minang: f64,
    maxang: f64,
    lengthmin: f64,
    lengthmax: f64,
    distmin: f64,
    my_s_shape: SectionShape,
    my_t_conv: ParameterisationType,
    // Scratch of ComputeValues, which reuses it when neither X nor the parameter has changed.
    d3u1: Vec3,
    d3v1: Vec3,
    d3uuv1: Vec3,
    d3uvv1: Vec3,
    d3u2: Vec3,
    d3v2: Vec3,
    d3uuv2: Vec3,
    d3uvv2: Vec3,
    d1gui: Vec3,
    d2gui: Vec3,
    d3gui: Vec3,
    ptgui: Pnt,
    invnormtg: f64,
    dinvnormtg: f64,
    error: Option<Error>,
}

impl BlendFuncEvolRad {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor, law: LawFunc) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: c.clone(),
            tcurv: c.clone(),
            fevol: law.clone(),
            tevol: law.clone(),
            pts1: Pnt::default(),
            pts2: Pnt::default(),
            istangent: true,
            tg1: Vec3::default(),
            tg12d: Vec2d::default(),
            tg2: Vec3::default(),
            tg22d: Vec2d::default(),
            param: 0.0,
            sg1: 0.0,
            sg2: 0.0,
            ray: 0.0,
            dray: 0.0,
            d2ray: 0.0,
            choix: 0,
            my_x_order: -1,
            my_t_order: -1,
            xval: Vector::new(1, 4),
            tval: -9.876e100,
            d1u1: Vec3::default(),
            d1u2: Vec3::default(),
            d1v1: Vec3::default(),
            d1v2: Vec3::default(),
            d2u1: Vec3::default(),
            d2v1: Vec3::default(),
            d2uv1: Vec3::default(),
            d2u2: Vec3::default(),
            d2v2: Vec3::default(),
            d2uv2: Vec3::default(),
            dn1w: Vec3::default(),
            dn2w: Vec3::default(),
            d2n1w: Vec3::default(),
            d2n2w: Vec3::default(),
            nplan: Vec3::default(),
            nsurf1: Vec3::default(),
            nsurf2: Vec3::default(),
            dns1u1: Vec3::default(),
            dns1u2: Vec3::default(),
            dns1v1: Vec3::default(),
            dns1v2: Vec3::default(),
            dnplan: Vec3::default(),
            d2nplan: Vec3::default(),
            dnsurf1: Vec3::default(),
            dnsurf2: Vec3::default(),
            dndu1: Vec3::default(),
            dndu2: Vec3::default(),
            dndv1: Vec3::default(),
            dndv2: Vec3::default(),
            d2ndu1: Vec3::default(),
            d2ndu2: Vec3::default(),
            d2ndv1: Vec3::default(),
            d2ndv2: Vec3::default(),
            d2nduv1: Vec3::default(),
            d2nduv2: Vec3::default(),
            d2ndtu1: Vec3::default(),
            d2ndtu2: Vec3::default(),
            d2ndtv1: Vec3::default(),
            d2ndtv2: Vec3::default(),
            e: Vector::new(1, 4),
            dedx: Matrix::new(1, 4, 1, 4),
            dedt: Vector::new(1, 4),
            d2edx2: BlendFuncTensor::new(4, 4, 4),
            d2edxdt: Matrix::new(1, 4, 1, 4),
            d2edt2: Vector::new(1, 4),
            minang: f64::MAX,
            maxang: f64::MIN,
            lengthmin: f64::MAX,
            lengthmax: f64::MIN,
            distmin: f64::MAX,
            my_s_shape: SectionShape::Rational,
            my_t_conv: ParameterisationType::TgtThetaOver2,
            d3u1: Vec3::default(),
            d3v1: Vec3::default(),
            d3uuv1: Vec3::default(),
            d3uvv1: Vec3::default(),
            d3u2: Vec3::default(),
            d3v2: Vec3::default(),
            d3uuv2: Vec3::default(),
            d3uvv2: Vec3::default(),
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            d3gui: Vec3::default(),
            ptgui: Pnt::default(),
            invnormtg: 0.0,
            dinvnormtg: 0.0,
            error: None,
        }
    }
    /* REST         self.xval.init(-9.876e100); */
    pub fn nb_equations(&self) -> i32 {
        4
    }

    pub fn set_choix(&mut self, choix: i32) {
        self.choix = choix;
        match self.choix {
            1 | 2 => {
                self.sg1 = -1.0;
                self.sg2 = -1.0;
            }
            3 | 4 => {
                self.sg1 = 1.0;
                self.sg2 = -1.0;
            }
            5 | 6 => {
                self.sg1 = 1.0;
                self.sg2 = 1.0;
            }
            7 | 8 => {
                self.sg1 = -1.0;
                self.sg2 = 1.0;
            }
            _ => {
                self.sg2 = -1.0;
                self.sg1 = self.sg2;
            }
        }
    }

    pub fn set_section_shape(&mut self, type_section: SectionShape) {
        self.my_s_shape = type_section;
    }

    pub fn compute_values(&mut self, x: &Vector, order: i32, by_param: bool, param: f64) -> Result<bool> {
        // Per-thread scratch, reused across calls via the t_OK / myX_OK guards below.
        let mut t = param;
        // Case of implicit parameter
        if !by_param {
            t = self.param;
        }
        // The work is done already?
        let mut l_x_ok = order <= self.my_x_order;
        let mut ii = 1;
        while (ii <= x.length()) && l_x_ok {
            l_x_ok = x[ii] == self.xval[ii];
            ii += 1;
        }
        let t_ok = (t == self.tval) && ((order <= self.my_t_order) || (!by_param));
        if l_x_ok && (t_ok) {
            return Ok(true);
        }
        // Processing of t
        if !t_ok {
            self.tval = t;
            if by_param {
                self.my_t_order = order;
            } else {
                self.my_t_order = 0;
            }
            //----- Positioning on the curve and the law----------------
            match self.my_t_order {
                0 => {
                    let r = self.tcurv.d1(t)?;
                    self.ptgui = r.p;
                    self.d1gui = r.d1;
                    self.nplan = self.d1gui.normalized()?;
                    self.ray = self.tevol.value(t)?;
                }
                1 => {
                    let r = self.tcurv.d2(t)?;
                    self.ptgui = r.p;
                    self.d1gui = r.d1;
                    self.d2gui = r.d2;
                    self.nplan = self.d1gui.normalized()?;
                    self.invnormtg = (1.0) / self.d1gui.magnitude();
                    self.dnplan = linear2(
                        self.invnormtg,
                        self.d2gui,
                        -self.invnormtg * (self.nplan.dot(&self.d2gui)),
                        self.nplan,
                    );
                    (self.ray, self.dray) = self.tevol.d1(t)?;
                }
                2 => {
                    let r = self.tcurv.d3(t)?;
                    self.ptgui = r.p;
                    self.d1gui = r.d1;
                    self.d2gui = r.d2;
                    self.d3gui = r.d3;
                    self.nplan = self.d1gui.normalized()?;
                    self.invnormtg = (1.0) / self.d1gui.magnitude();
                    self.dnplan = linear2(
                        self.invnormtg,
                        self.d2gui,
                        -self.invnormtg * (self.nplan.dot(&self.d2gui)),
                        self.nplan,
                    );
                    self.dinvnormtg = -self.nplan.dot(&self.d2gui) * self.invnormtg * self.invnormtg;
                    self.d2nplan = linear2(self.invnormtg, self.d3gui, self.dinvnormtg, self.d2gui);
                    let aux = self.dinvnormtg * (self.nplan.dot(&self.d2gui))
                        + self.invnormtg * (self.dnplan.dot(&self.d2gui) + self.nplan.dot(&self.d3gui));
                    self.d2nplan = linear2_plus(
                        -self.invnormtg * (self.nplan.dot(&self.d2gui)),
                        self.dnplan,
                        -aux,
                        self.nplan,
                        self.d2nplan,
                    );
                    (self.ray, self.dray, self.d2ray) = self.tevol.d2(t)?;
                }
                _ => {
                    return Ok(false);
                }
            }
        }
        // Processing of X
        if !l_x_ok {
            self.xval = x.clone();
            self.my_x_order = order;
            //-------------- Positioning on surfaces -----------------
            match self.my_x_order {
                0 => {
                    let r = self.surf1.d1(x[1], x[2])?;
                    self.pts1 = r.p;
                    self.d1u1 = r.d1u;
                    self.d1v1 = r.d1v;
                    self.nsurf1 = self.d1u1.crossed(&self.d1v1);
                    let r = self.surf2.d1(x[3], x[4])?;
                    self.pts2 = r.p;
                    self.d1u2 = r.d1u;
                    self.d1v2 = r.d1v;
                    self.nsurf2 = self.d1u2.crossed(&self.d1v2);
                }
                1 => {
                    let r = self.surf1.d2(x[1], x[2])?;
                    self.pts1 = r.p;
                    self.d1u1 = r.d1u;
                    self.d1v1 = r.d1v;
                    self.d2u1 = r.d2u;
                    self.d2v1 = r.d2v;
                    self.d2uv1 = r.d2uv;
                    self.nsurf1 = self.d1u1.crossed(&self.d1v1);
                    self.dns1u1 = self.d2u1.crossed(&self.d1v1).added(&self.d1u1.crossed(&self.d2uv1));
                    self.dns1v1 = self.d2uv1.crossed(&self.d1v1).added(&self.d1u1.crossed(&self.d2v1));
                    let r = self.surf2.d2(x[3], x[4])?;
                    self.pts2 = r.p;
                    self.d1u2 = r.d1u;
                    self.d1v2 = r.d1v;
                    self.d2u2 = r.d2u;
                    self.d2v2 = r.d2v;
                    self.d2uv2 = r.d2uv;
                    self.nsurf2 = self.d1u2.crossed(&self.d1v2);
                    self.dns1u2 = self.d2u2.crossed(&self.d1v2).added(&self.d1u2.crossed(&self.d2uv2));
                    self.dns1v2 = self.d2uv2.crossed(&self.d1v2).added(&self.d1u2.crossed(&self.d2v2));
                }
                2 => {
                    let r = self.surf1.d3(x[1], x[2])?;
                    self.pts1 = r.p;
                    self.d1u1 = r.d1u;
                    self.d1v1 = r.d1v;
                    self.d2u1 = r.d2u;
                    self.d2v1 = r.d2v;
                    self.d2uv1 = r.d2uv;
                    self.d3u1 = r.d3u;
                    self.d3v1 = r.d3v;
                    self.d3uuv1 = r.d3uuv;
                    self.d3uvv1 = r.d3uvv;
                    self.nsurf1 = self.d1u1.crossed(&self.d1v1);
                    let r = self.surf2.d3(x[3], x[4])?;
                    self.pts2 = r.p;
                    self.d1u2 = r.d1u;
                    self.d1v2 = r.d1v;
                    self.d2u2 = r.d2u;
                    self.d2v2 = r.d2v;
                    self.d2uv2 = r.d2uv;
                    self.d3u2 = r.d3u;
                    self.d3v2 = r.d3v;
                    self.d3uuv2 = r.d3uuv;
                    self.d3uvv2 = r.d3uvv;
                    self.nsurf2 = self.d1u2.crossed(&self.d1v2);
                }
                _ => {
                    return Ok(false);
                }
            }
            // Case of degenerated surfaces
            if self.nsurf1.magnitude() < 1.0e-15 {
                //     gp_Vec normal;
                let p = Pnt2d::new(x[1], x[2]);
                if order == 0 {
                    compute_normal(&self.surf1, p, &mut self.nsurf1)?;
                } else {
                    compute_d_normal(&self.surf1, p, &mut self.nsurf1, &mut self.dns1u1, &mut self.dns1v1)?;
                }
            }
            if self.nsurf2.magnitude() < 1.0e-15 {
                //     gp_Vec normal;
                let p = Pnt2d::new(x[3], x[4]);
                if order == 0 {
                    compute_normal(&self.surf2, p, &mut self.nsurf2)?;
                } else {
                    compute_d_normal(&self.surf2, p, &mut self.nsurf2, &mut self.dns1u2, &mut self.dns1v2)?;
                }
            }
        }
        // -------------------- Positioning of order 0 ---------------------
        let ray1 = self.sg1 * self.ray;
        let ray2 = self.sg2 * self.ray;
        let the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        self.e[1] = (self.nplan.x() * (self.pts1.x() + self.pts2.x())
            + self.nplan.y() * (self.pts1.y() + self.pts2.y())
            + self.nplan.z() * (self.pts1.z() + self.pts2.z()))
            / 2.0
            + the_d;
        let ncrossns1 = self.nplan.crossed(&self.nsurf1);
        let ncrossns2 = self.nplan.crossed(&self.nsurf2);
        let mut invnorm1 = ncrossns1.magnitude();
        let mut invnorm2 = ncrossns2.magnitude();
        if invnorm1 > 1.0e-15 {
            invnorm1 = (1.0) / invnorm1;
        } else {
            // Unsatisfactory, but it is not necessary to stop
            invnorm1 = 1.0;
        }
        if invnorm2 > 1.0e-15 {
            invnorm2 = (1.0) / invnorm2;
        } else {
            // Unsatisfactory, but it is not necessary to stop
            invnorm2 = 1.0;
        }
        let ndotns1 = self.nplan.dot(&self.nsurf1);
        let ndotns2 = self.nplan.dot(&self.nsurf2);
        let mut n1 = linear2(ndotns1, self.nplan, -1.0, self.nsurf1);
        n1.multiply(invnorm1);
        let mut n2 = linear2(ndotns2, self.nplan, -1.0, self.nsurf2);
        n2.multiply(invnorm2);
        let mut resul = linear2_plus(ray1, n1, -ray2, n2, Vec3::from_points(&self.pts2, &self.pts1));
        self.e[2] = resul.x();
        self.e[3] = resul.y();
        self.e[4] = resul.z();
        // -------------------- Positioning of order 1 ---------------------
        if order >= 1 {
            self.dedx[(1, 1)] = self.nplan.dot(&self.d1u1) / 2.0;
            self.dedx[(1, 2)] = self.nplan.dot(&self.d1v1) / 2.0;
            self.dedx[(1, 3)] = self.nplan.dot(&self.d1u2) / 2.0;
            self.dedx[(1, 4)] = self.nplan.dot(&self.d1v2) / 2.0;
            let mut cube = invnorm1 * invnorm1 * invnorm1;
            // Derived compared to u1
            let mut grosterme = -ncrossns1.dot(&self.nplan.crossed(&self.dns1u1)) * cube;
            self.dndu1 = linear3(
                grosterme * ndotns1 + invnorm1 * self.nplan.dot(&self.dns1u1),
                self.nplan,
                -grosterme,
                self.nsurf1,
                -invnorm1,
                self.dns1u1,
            );
            resul = linear1_plus(ray1, self.dndu1, self.d1u1);
            self.dedx[(2, 1)] = resul.x();
            self.dedx[(3, 1)] = resul.y();
            self.dedx[(4, 1)] = resul.z();
            // Derived compared to v1
            grosterme = -ncrossns1.dot(&self.nplan.crossed(&self.dns1v1)) * cube;
            self.dndv1 = linear3(
                grosterme * ndotns1 + invnorm1 * self.nplan.dot(&self.dns1v1),
                self.nplan,
                -grosterme,
                self.nsurf1,
                -invnorm1,
                self.dns1v1,
            );
            resul = linear1_plus(ray1, self.dndv1, self.d1v1);
            self.dedx[(2, 2)] = resul.x();
            self.dedx[(3, 2)] = resul.y();
            self.dedx[(4, 2)] = resul.z();
            cube = invnorm2 * invnorm2 * invnorm2;
            // Derivee par rapport a u2
            grosterme = -ncrossns2.dot(&self.nplan.crossed(&self.dns1u2)) * cube;
            self.dndu2 = linear3(
                grosterme * ndotns2 + invnorm2 * self.nplan.dot(&self.dns1u2),
                self.nplan,
                -grosterme,
                self.nsurf2,
                -invnorm2,
                self.dns1u2,
            );
            resul = linear2(-ray2, self.dndu2, -1.0, self.d1u2);
            self.dedx[(2, 3)] = resul.x();
            self.dedx[(3, 3)] = resul.y();
            self.dedx[(4, 3)] = resul.z();
            // Derived compared to v2
            grosterme = -ncrossns2.dot(&self.nplan.crossed(&self.dns1v2)) * cube;
            self.dndv2 = linear3(
                grosterme * ndotns2 + invnorm2 * self.nplan.dot(&self.dns1v2),
                self.nplan,
                -grosterme,
                self.nsurf2,
                -invnorm2,
                self.dns1v2,
            );
            resul = linear2(-ray2, self.dndv2, -1.0, self.d1v2);
            self.dedx[(2, 4)] = resul.x();
            self.dedx[(3, 4)] = resul.y();
            self.dedx[(4, 4)] = resul.z();
            let mut temp = Vec3::default();
            if by_param {
                temp.set_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz());
                // Derived from n1 compared to w
                grosterme = ncrossns1.dot(&self.dnplan.crossed(&self.nsurf1)) * invnorm1 * invnorm1;
                self.dn1w = linear3(
                    (self.dnplan.dot(&self.nsurf1) - grosterme * ndotns1) * invnorm1,
                    self.nplan,
                    ndotns1 * invnorm1,
                    self.dnplan,
                    grosterme * invnorm1,
                    self.nsurf1,
                );
                // Derived from n2 compared to w
                grosterme = ncrossns2.dot(&self.dnplan.crossed(&self.nsurf2)) * invnorm2 * invnorm2;
                self.dn2w = linear3(
                    (self.dnplan.dot(&self.nsurf2) - grosterme * ndotns2) * invnorm2,
                    self.nplan,
                    ndotns2 * invnorm2,
                    self.dnplan,
                    grosterme * invnorm2,
                    self.nsurf2,
                );
                self.dedt[1] = self.dnplan.dot(&temp) - 1.0 / self.invnormtg;
                temp = linear2(ray2, self.dn2w, self.sg2 * self.dray, n2);
                resul = linear3(ray1, self.dn1w, self.sg1 * self.dray, n1, -1.0, temp);
                self.dedt[2] = resul.x();
                self.dedt[3] = resul.y();
                self.dedt[4] = resul.z();
            }
            // ------   Positioning of order 2  -----------------------------
            if order == 2 {
                //     gp_Vec d2ndu1,  d2ndu2, d2ndv1, d2ndv2, d2nduv1, d2nduv2;
                self.d2edx2.init(0.0);
                self.d2edx2[(1, 1, 1)] = self.nplan.dot(&self.d2u1) / 2.0;
                self.d2edx2[(1, 1, 2)] = self.nplan.dot(&self.d2uv1) / 2.0;
                self.d2edx2[(1, 2, 1)] = self.d2edx2[(1, 1, 2)];
                self.d2edx2[(1, 2, 2)] = self.nplan.dot(&self.d2v1) / 2.0;
                self.d2edx2[(1, 3, 3)] = self.nplan.dot(&self.d2u2) / 2.0;
                self.d2edx2[(1, 3, 4)] = self.nplan.dot(&self.d2uv2) / 2.0;
                self.d2edx2[(1, 4, 3)] = self.d2edx2[(1, 3, 4)];
                self.d2edx2[(1, 4, 4)] = self.nplan.dot(&self.d2v2) / 2.0;
                // ================
                // ==  Surface 1 ==
                // ================
                let mut carre = invnorm1 * invnorm1;
                cube = carre * invnorm1;
                // Derived double compared to u1
                // Derived from the norm
                let d2ns1u1 = linear3(
                    1.0,
                    self.d3u1.crossed(&self.d1v1),
                    2.0,
                    self.d2u1.crossed(&self.d2uv1),
                    1.0,
                    self.d1u1.crossed(&self.d3uuv1),
                );
                let mut d_prim = ncrossns1.dot(&self.nplan.crossed(&self.dns1u1));
                let mut smallterm = -2.0 * d_prim * cube;
                let mut d_secn =
                    ncrossns1.dot(&self.nplan.crossed(&d2ns1u1)) + self.nplan.crossed(&self.dns1u1).square_magnitude();
                grosterme = (3.0 * d_prim * d_prim * carre - d_secn) * cube;
                temp = linear2(grosterme * ndotns1, self.nplan, -grosterme, self.nsurf1);
                let mut p1 = self.nplan.dot(&self.dns1u1);
                let mut p2 = self.nplan.dot(&d2ns1u1);
                self.d2ndu1 = linear3(
                    invnorm1 * p2 + smallterm * p1,
                    self.nplan,
                    -smallterm,
                    self.dns1u1,
                    -invnorm1,
                    d2ns1u1,
                );
                self.d2ndu1 += temp;
                resul = linear1_plus(ray1, self.d2ndu1, self.d2u1);
                self.d2edx2[(2, 1, 1)] = resul.x();
                self.d2edx2[(3, 1, 1)] = resul.y();
                self.d2edx2[(4, 1, 1)] = resul.z();
                // Derived double compared to u1, v1
                // Derived from the norm
                let d2ns1uv1 = (self.d3uuv1.crossed(&self.d1v1))
                    + (self.d2u1.crossed(&self.d2v1))
                    + (self.d1u1.crossed(&self.d3uvv1));
                let mut uterm = ncrossns1.dot(&self.nplan.crossed(&self.dns1u1));
                let mut vterm = ncrossns1.dot(&self.nplan.crossed(&self.dns1v1));
                d_secn = self.nplan.crossed(&self.dns1v1).dot(&self.nplan.crossed(&self.dns1u1))
                    + ncrossns1.dot(&self.nplan.crossed(&d2ns1uv1));
                grosterme = (3.0 * uterm * vterm * carre - d_secn) * cube;
                // and only now
                uterm *= -cube;
                vterm *= -cube;
                p1 = self.nplan.dot(&self.dns1u1);
                p2 = self.nplan.dot(&self.dns1v1);
                temp = linear3(
                    grosterme * ndotns1,
                    self.nplan,
                    -grosterme,
                    self.nsurf1,
                    -invnorm1,
                    d2ns1uv1,
                );
                self.d2nduv1 = linear3(
                    invnorm1 * self.nplan.dot(&d2ns1uv1) + uterm * p2 + vterm * p1,
                    self.nplan,
                    -uterm,
                    self.dns1v1,
                    -vterm,
                    self.dns1u1,
                );
                self.d2nduv1 += temp;
                resul = linear1_plus(ray1, self.d2nduv1, self.d2uv1);
                self.d2edx2[(2, 1, 2)] = resul.x();
                self.d2edx2[(2, 2, 1)] = self.d2edx2[(2, 1, 2)];
                self.d2edx2[(3, 1, 2)] = resul.y();
                self.d2edx2[(3, 2, 1)] = self.d2edx2[(3, 1, 2)];
                self.d2edx2[(4, 1, 2)] = resul.z();
                self.d2edx2[(4, 2, 1)] = self.d2edx2[(4, 1, 2)];
                // Derived double compared to v1
                // Derived from the norm
                let d2ns1v1 = linear3(
                    1.0,
                    self.d1u1.crossed(&self.d3v1),
                    2.0,
                    self.d2uv1.crossed(&self.d2v1),
                    1.0,
                    self.d3uvv1.crossed(&self.d1v1),
                );
                d_prim = ncrossns1.dot(&self.nplan.crossed(&self.dns1v1));
                smallterm = -2.0 * d_prim * cube;
                d_secn =
                    ncrossns1.dot(&self.nplan.crossed(&d2ns1v1)) + self.nplan.crossed(&self.dns1v1).square_magnitude();
                grosterme = (3.0 * d_prim * d_prim * carre - d_secn) * cube;
                p1 = self.nplan.dot(&self.dns1v1);
                p2 = self.nplan.dot(&d2ns1v1);
                temp = linear2(grosterme * ndotns1, self.nplan, -grosterme, self.nsurf1);
                self.d2ndv1 = linear3(
                    invnorm1 * p2 + smallterm * p1,
                    self.nplan,
                    -smallterm,
                    self.dns1v1,
                    -invnorm1,
                    d2ns1v1,
                );
                self.d2ndv1 += temp;
                resul = linear1_plus(ray1, self.d2ndv1, self.d2v1);
                self.d2edx2[(2, 2, 2)] = resul.x();
                self.d2edx2[(3, 2, 2)] = resul.y();
                self.d2edx2[(4, 2, 2)] = resul.z();
                // ================
                // ==  Surface 2 ==
                // ================
                carre = invnorm2 * invnorm2;
                cube = carre * invnorm2;
                // Derived double compared to u2
                // Derived from the norm
                let d2ns1u2 = linear3(
                    1.0,
                    self.d3u2.crossed(&self.d1v2),
                    2.0,
                    self.d2u2.crossed(&self.d2uv2),
                    1.0,
                    self.d1u2.crossed(&self.d3uuv2),
                );
                d_prim = ncrossns2.dot(&self.nplan.crossed(&self.dns1u2));
                smallterm = -2.0 * d_prim * cube;
                d_secn =
                    ncrossns2.dot(&self.nplan.crossed(&d2ns1u2)) + self.nplan.crossed(&self.dns1u2).square_magnitude();
                grosterme = (3.0 * d_prim * d_prim * carre - d_secn) * cube;
                temp = linear2(grosterme * ndotns2, self.nplan, -grosterme, self.nsurf2);
                p1 = self.nplan.dot(&self.dns1u2);
                p2 = self.nplan.dot(&d2ns1u2);
                self.d2ndu2 = linear3(
                    invnorm2 * p2 + smallterm * p1,
                    self.nplan,
                    -smallterm,
                    self.dns1u2,
                    -invnorm2,
                    d2ns1u2,
                );
                self.d2ndu2 += temp;
                resul = linear2(-ray2, self.d2ndu2, -1.0, self.d2u2);
                self.d2edx2[(2, 3, 3)] = resul.x();
                self.d2edx2[(3, 3, 3)] = resul.y();
                self.d2edx2[(4, 3, 3)] = resul.z();
                // Derived double compared to u2, v2
                // Derived from the norm
                let d2ns1uv2 = (self.d3uuv2.crossed(&self.d1v2))
                    + (self.d2u2.crossed(&self.d2v2))
                    + (self.d1u2.crossed(&self.d3uvv2));
                uterm = ncrossns2.dot(&self.nplan.crossed(&self.dns1u2));
                vterm = ncrossns2.dot(&self.nplan.crossed(&self.dns1v2));
                d_secn = self.nplan.crossed(&self.dns1v2).dot(&self.nplan.crossed(&self.dns1u2))
                    + ncrossns2.dot(&self.nplan.crossed(&d2ns1uv2));
                grosterme = (3.0 * uterm * vterm * carre - d_secn) * cube;
                // and only now
                uterm *= -cube;
                vterm *= -cube;
                p1 = self.nplan.dot(&self.dns1u2);
                p2 = self.nplan.dot(&self.dns1v2);
                temp = linear3(
                    grosterme * ndotns2,
                    self.nplan,
                    -grosterme,
                    self.nsurf2,
                    -invnorm2,
                    d2ns1uv2,
                );
                self.d2nduv2 = linear3(
                    invnorm2 * self.nplan.dot(&d2ns1uv2) + uterm * p2 + vterm * p1,
                    self.nplan,
                    -uterm,
                    self.dns1v2,
                    -vterm,
                    self.dns1u2,
                );
                self.d2nduv2 += temp;
                resul = linear2(-ray2, self.d2nduv2, -1.0, self.d2uv2);
                self.d2edx2[(2, 3, 4)] = resul.x();
                self.d2edx2[(2, 4, 3)] = self.d2edx2[(2, 3, 4)];
                self.d2edx2[(3, 3, 4)] = resul.y();
                self.d2edx2[(3, 4, 3)] = self.d2edx2[(3, 3, 4)];
                self.d2edx2[(4, 3, 4)] = resul.z();
                self.d2edx2[(4, 4, 3)] = self.d2edx2[(4, 3, 4)];
                // Derived double compared to v2
                // Derived from the norm
                let d2ns1v2 = linear3(
                    1.0,
                    self.d1u2.crossed(&self.d3v2),
                    2.0,
                    self.d2uv2.crossed(&self.d2v2),
                    1.0,
                    self.d3uvv2.crossed(&self.d1v2),
                );
                d_prim = ncrossns2.dot(&self.nplan.crossed(&self.dns1v2));
                smallterm = -2.0 * d_prim * cube;
                d_secn =
                    ncrossns2.dot(&self.nplan.crossed(&d2ns1v2)) + self.nplan.crossed(&self.dns1v2).square_magnitude();
                grosterme = (3.0 * d_prim * d_prim * carre - d_secn) * cube;
                p1 = self.nplan.dot(&self.dns1v2);
                p2 = self.nplan.dot(&d2ns1v2);
                temp = linear2(grosterme * ndotns2, self.nplan, -grosterme, self.nsurf2);
                self.d2ndv2 = linear3(
                    invnorm2 * p2 + smallterm * p1,
                    self.nplan,
                    -smallterm,
                    self.dns1v2,
                    -invnorm2,
                    d2ns1v2,
                );
                self.d2ndv2 += temp;
                resul = linear2(-ray2, self.d2ndv2, -1.0, self.d2v2);
                self.d2edx2[(2, 4, 4)] = resul.x();
                self.d2edx2[(3, 4, 4)] = resul.y();
                self.d2edx2[(4, 4, 4)] = resul.z();
                if by_param {
                    //  ---------- Double Derivation on t, X --------------------------
                    self.d2edxdt[(1, 1)] = self.dnplan.dot(&self.d1u1) / 2.0;
                    self.d2edxdt[(1, 2)] = self.dnplan.dot(&self.d1v1) / 2.0;
                    self.d2edxdt[(1, 3)] = self.dnplan.dot(&self.d1u2) / 2.0;
                    self.d2edxdt[(1, 4)] = self.dnplan.dot(&self.d1v2) / 2.0;
                    carre = invnorm1 * invnorm1;
                    cube = carre * invnorm1;
                    //--> Derived compared to u1 and t
                    let mut tterm = ncrossns1.dot(&self.dnplan.crossed(&self.nsurf1));
                    smallterm = -tterm * cube;
                    // Derived from the norm
                    uterm = ncrossns1.dot(&self.nplan.crossed(&self.dns1u1));
                    d_secn = self.nplan.crossed(&self.dns1u1).dot(&self.dnplan.crossed(&self.nsurf1))
                        + ncrossns1.dot(&self.dnplan.crossed(&self.dns1u1));
                    grosterme = (3.0 * uterm * tterm * carre - d_secn) * cube;
                    uterm *= -cube;
                    p1 = self.dnplan.dot(&self.nsurf1);
                    p2 = self.nplan.dot(&self.dns1u1);
                    let mut p12 = self.dnplan.dot(&self.dns1u1);
                    self.d2ndtu1 = linear3(
                        invnorm1 * p12 + smallterm * p2 + uterm * p1 + grosterme * ndotns1,
                        self.nplan,
                        invnorm1 * p2 + uterm * ndotns1,
                        self.dnplan,
                        -smallterm,
                        self.dns1u1,
                    );
                    self.d2ndtu1 -= self.nsurf1 * grosterme;
                    resul = linear2(ray1, self.d2ndtu1, self.sg1 * self.dray, self.dndu1);
                    self.d2edxdt[(2, 1)] = resul.x();
                    self.d2edxdt[(3, 1)] = resul.y();
                    self.d2edxdt[(4, 1)] = resul.z();
                    //--> Derived compared to v1 and t
                    // Derived from the norm
                    uterm = ncrossns1.dot(&self.nplan.crossed(&self.dns1v1));
                    d_secn = self.nplan.crossed(&self.dns1v1).dot(&self.dnplan.crossed(&self.nsurf1))
                        + ncrossns1.dot(&self.dnplan.crossed(&self.dns1v1));
                    grosterme = (3.0 * uterm * tterm * carre - d_secn) * cube;
                    uterm *= -cube;
                    p1 = self.dnplan.dot(&self.nsurf1);
                    p2 = self.nplan.dot(&self.dns1v1);
                    p12 = self.dnplan.dot(&self.dns1v1);
                    self.d2ndtv1 = linear3(
                        invnorm1 * p12 + uterm * p1 + smallterm * p2 + grosterme * ndotns1,
                        self.nplan,
                        invnorm1 * p2 + uterm * ndotns1,
                        self.dnplan,
                        -smallterm,
                        self.dns1v1,
                    );
                    self.d2ndtv1 -= self.nsurf1 * grosterme;
                    resul = linear2(ray1, self.d2ndtv1, self.sg1 * self.dray, self.dndv1);
                    self.d2edxdt[(2, 2)] = resul.x();
                    self.d2edxdt[(3, 2)] = resul.y();
                    self.d2edxdt[(4, 2)] = resul.z();
                    carre = invnorm2 * invnorm2;
                    cube = carre * invnorm2;
                    //--> Derived compared to u2 and t
                    tterm = ncrossns2.dot(&self.dnplan.crossed(&self.nsurf2));
                    smallterm = -tterm * cube;
                    // Derived from the norm
                    uterm = ncrossns2.dot(&self.nplan.crossed(&self.dns1u2));
                    d_secn = self.nplan.crossed(&self.dns1u2).dot(&self.dnplan.crossed(&self.nsurf2))
                        + ncrossns2.dot(&self.dnplan.crossed(&self.dns1u2));
                    grosterme = (3.0 * uterm * tterm * carre - d_secn) * cube;
                    uterm *= -cube;
                    p1 = self.dnplan.dot(&self.nsurf2);
                    p2 = self.nplan.dot(&self.dns1u2);
                    p12 = self.dnplan.dot(&self.dns1u2);
                    self.d2ndtu2 = linear3(
                        invnorm2 * p12 + smallterm * p2 + uterm * p1 + grosterme * ndotns2,
                        self.nplan,
                        invnorm2 * p2 + uterm * ndotns2,
                        self.dnplan,
                        -smallterm,
                        self.dns1u2,
                    );
                    self.d2ndtu2 -= self.nsurf2 * grosterme;
                    resul = linear2(-ray2, self.d2ndtu2, -self.sg2 * self.dray, self.dndu2);
                    self.d2edxdt[(2, 3)] = resul.x();
                    self.d2edxdt[(3, 3)] = resul.y();
                    self.d2edxdt[(4, 3)] = resul.z();
                    //--> Derived compared to v2 and t
                    // Derived from the norm
                    uterm = ncrossns2.dot(&self.nplan.crossed(&self.dns1v2));
                    d_secn = self.nplan.crossed(&self.dns1v2).dot(&self.dnplan.crossed(&self.nsurf2))
                        + ncrossns2.dot(&self.dnplan.crossed(&self.dns1v2));
                    grosterme = (3.0 * uterm * tterm * carre - d_secn) * cube;
                    uterm *= -cube;
                    p1 = self.dnplan.dot(&self.nsurf2);
                    p2 = self.nplan.dot(&self.dns1v2);
                    p12 = self.dnplan.dot(&self.dns1v2);
                    self.d2ndtv2 = linear3(
                        invnorm2 * p12 + smallterm * p2 + uterm * p1 + grosterme * ndotns2,
                        self.nplan,
                        invnorm2 * p2 + uterm * ndotns2,
                        self.dnplan,
                        -smallterm,
                        self.dns1v2,
                    );
                    self.d2ndtv2 -= self.nsurf2 * grosterme;
                    resul = linear2(-ray2, self.d2ndtv2, -self.sg2 * self.dray, self.dndv2);
                    self.d2edxdt[(2, 4)] = resul.x();
                    self.d2edxdt[(3, 4)] = resul.y();
                    self.d2edxdt[(4, 4)] = resul.z();
                    //  ---------- Double derivation on t -----------------------------
                    // Derived from n1 compared to w
                    carre = invnorm1 * invnorm1;
                    cube = carre * invnorm1;
                    // Derived from the norm
                    d_prim = ncrossns1.dot(&self.dnplan.crossed(&self.nsurf1));
                    smallterm = -2.0 * d_prim * cube;
                    d_secn = self.dnplan.crossed(&self.nsurf1).square_magnitude()
                        + ncrossns1.dot(&self.d2nplan.crossed(&self.nsurf1));
                    grosterme = (3.0 * d_prim * d_prim * carre - d_secn) * cube;
                    p1 = self.dnplan.dot(&self.nsurf1);
                    p2 = self.d2nplan.dot(&self.nsurf1);
                    temp = linear2(grosterme * ndotns1, self.nplan, -grosterme, self.nsurf1);
                    self.d2n1w = linear3(
                        smallterm * p1 + invnorm1 * p2,
                        self.nplan,
                        smallterm * ndotns1 + 2.0 * invnorm1 * p1,
                        self.dnplan,
                        ndotns1 * invnorm1,
                        self.d2nplan,
                    );
                    self.d2n1w += temp;
                    // Derived from n2 compared to w
                    carre = invnorm2 * invnorm2;
                    cube = carre * invnorm2;
                    // Derived from the norm
                    d_prim = ncrossns2.dot(&self.dnplan.crossed(&self.nsurf2));
                    smallterm = -2.0 * d_prim * cube;
                    d_secn = self.dnplan.crossed(&self.nsurf2).square_magnitude()
                        + ncrossns2.dot(&self.d2nplan.crossed(&self.nsurf2));
                    grosterme = (3.0 * d_prim * d_prim * carre - d_secn) * cube;
                    p1 = self.dnplan.dot(&self.nsurf2);
                    p2 = self.d2nplan.dot(&self.nsurf2);
                    temp = linear2(grosterme * ndotns2, self.nplan, -grosterme, self.nsurf2);
                    self.d2n2w = linear3(
                        smallterm * p1 + invnorm2 * p2,
                        self.nplan,
                        smallterm * ndotns2 + 2.0 * invnorm2 * p1,
                        self.dnplan,
                        ndotns2 * invnorm2,
                        self.d2nplan,
                    );
                    self.d2n2w += temp;
                    temp.set_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz());
                    self.d2edt2[1] =
                        self.d2nplan.dot(&temp) - 2.0 * self.dnplan.dot(&self.d1gui) - self.nplan.dot(&self.d2gui);
                    resul = linear3(
                        ray1,
                        self.d2n1w,
                        2.0 * self.sg1 * self.dray,
                        self.dn1w,
                        self.sg1 * self.d2ray,
                        n1,
                    );
                    temp = linear3(
                        ray2,
                        self.d2n2w,
                        2.0 * self.sg2 * self.dray,
                        self.dn2w,
                        self.sg2 * self.d2ray,
                        n2,
                    );
                    resul -= temp;
                    self.d2edt2[2] = resul.x();
                    self.d2edt2[3] = resul.y();
                    self.d2edt2[4] = resul.z();
                }
            }
        }
        Ok(true)
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        self.param = param;
        Ok(())
    }

    pub fn set_bounds(&mut self, first: f64, last: f64) -> Result<()> {
        self.tcurv = self.curv.trim(first, last, 1.0e-12)?;
        self.tevol = self.fevol.trim(first, last, 1.0e-12)?;
        Ok(())
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.surf1.u_resolution(tol)?;
        tolerance[2] = self.surf1.v_resolution(tol)?;
        tolerance[3] = self.surf2.u_resolution(tol)?;
        tolerance[4] = self.surf2.v_resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.surf1.first_u_parameter();
        inf_bound[2] = self.surf1.first_v_parameter();
        inf_bound[3] = self.surf2.first_u_parameter();
        inf_bound[4] = self.surf2.first_v_parameter();
        sup_bound[1] = self.surf1.last_u_parameter();
        sup_bound[2] = self.surf1.last_v_parameter();
        sup_bound[3] = self.surf2.last_u_parameter();
        sup_bound[4] = self.surf2.last_v_parameter();
        for i in 1..=4 {
            if !precision::is_infinite(inf_bound[i]) && !precision::is_infinite(sup_bound[i]) {
                let range = sup_bound[i] - inf_bound[i];
                inf_bound[i] -= range;
                sup_bound[i] += range;
            }
        }
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut ok = true;
        ok = self.compute_values(sol, 1, true, self.param)?;
        if self.e[1].abs() <= tol && self.e[2] * self.e[2] + self.e[3] * self.e[3] + self.e[4] * self.e[4] <= tol * tol
        {
            // ns1, ns2, np are copied locally to avoid crushing the fields !
            let mut ns1 = self.nsurf1;
            let mut ns2 = self.nsurf2;
            let _np = self.nplan;
            let mut norm = self.nplan.crossed(&ns1).magnitude();
            if norm < 1.0e-15 {
                // Unsatisfactory, but it is not necessary to stop
                norm = 1.0;
            }
            ns1 = linear2(self.nplan.dot(&ns1) / norm, self.nplan, -1.0 / norm, ns1);
            norm = self.nplan.crossed(&ns2).magnitude();
            if norm < 1.0e-15 {
                // Unsatisfactory, but it is not necessary to stop
                norm = 1.0;
            }
            ns2 = linear2(self.nplan.dot(&ns2) / norm, self.nplan, -1.0 / norm, ns2);
            let maxpiv = 1.0e-14;
            let resol = Gauss::new(&self.dedx, maxpiv)?;
            self.istangent = false;
            if resol.is_done() {
                let mut solution = Vector::new(1, 4);
                let mut tolerances = Vector::new(1, 4);
                self.get_tolerance(&mut tolerances, tol)?;
                resol.solve(&(-&self.dedt), &mut solution)?;
                let controle = self.dedt.added(&self.dedx.multiplied_vec(&solution));
                if controle[1].abs() > tolerances[1]
                    || controle[2].abs() > tolerances[2]
                    || controle[3].abs() > tolerances[3]
                    || controle[4].abs() > tolerances[4]
                {
                    self.istangent = true;
                }
                if !self.istangent {
                    self.tg1 = linear2(solution[1], self.d1u1, solution[2], self.d1v1);
                    self.tg2 = linear2(solution[3], self.d1u2, solution[4], self.d1v2);
                    self.tg12d.set_coord(solution[1], solution[2]);
                    self.tg22d.set_coord(solution[3], solution[4]);
                }
            } else {
                self.istangent = true;
            }
            // update of maxang
            if self.sg1 > 0.0 {
                // sg1*ray
                ns1.reverse();
            }
            if self.sg2 > 0.0 {
                // sg2*ray
                ns2.reverse();
            }
            let mut cosa = ns1.dot(&ns2);
            let mut sina = self.nplan.dot(&ns1.crossed(&ns2));
            if self.choix % 2 != 0 {
                // nplan is changed into -nplan
                sina = -sina;
            }
            if cosa > 1.0 {
                cosa = 1.0;
                sina = 0.0;
            }
            let mut angle = cosa.acos();
            // Reframing on ]-pi/2, 3pi/2]
            if sina < 0.0 {
                if cosa > 0.0 {
                    angle = -angle;
                } else {
                    angle = 2.0 * PI - angle;
                }
            }
            if angle.abs() > self.maxang {
                self.maxang = angle.abs();
            }
            if angle.abs() < self.minang {
                self.minang = angle.abs();
            }
            if (angle * self.ray).abs() < self.lengthmin {
                self.lengthmin = (angle * self.ray).abs();
            }
            if (angle * self.ray).abs() > self.lengthmax {
                self.lengthmax = (angle * self.ray).abs();
            }
            self.distmin = std_min(self.distmin, self.pts1.distance(&self.pts2));
            return Ok(ok);
        }
        self.istangent = true;
        Ok(false)
    }

    pub fn get_minimal_distance(&self) -> Result<f64> {
        Ok(self.distmin)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let ok = self.compute_values(x, 0, false, 0.0)?;
        *f = self.e.clone();
        Ok(ok)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let ok = self.compute_values(x, 1, false, 0.0)?;
        *d = self.dedx.clone();
        Ok(ok)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let ok = self.compute_values(x, 1, false, 0.0)?;
        *f = self.e.clone();
        *d = self.dedx.clone();
        Ok(ok)
    }

    pub fn tangent(&self, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        let nm_f: Vec3;
        let nm_l: Vec3;
        let mut ns1: Vec3;
        if (u1 != self.xval[1]) || (v1 != self.xval[2]) || (u2 != self.xval[3]) || (v2 != self.xval[4]) {
            let r = self.surf1.d1(u1, v1)?;
            let mut d1u = r.d1u;
            let mut d1v = r.d1v;
            ns1 = d1u.crossed(&d1v);
            nm_f = ns1;
            let r = self.surf2.d1(u2, v2)?;
            d1u = r.d1u;
            d1v = r.d1v;
            nm_l = d1u.crossed(&d1v);
        } else {
            ns1 = self.nsurf1;
            nm_f = ns1;
            nm_l = self.nsurf2;
        }
        let mut invnorm1 = self.nplan.crossed(&ns1).magnitude();
        if invnorm1 < 1.0e-15 {
            invnorm1 = 1.0;
        } else {
            invnorm1 = 1.0 / invnorm1;
        }
        ns1 = linear2(self.nplan.dot(&ns1) * invnorm1, self.nplan, -invnorm1, ns1);
        let mut center = Pnt::default();
        center.set_xyz(self.pts1.xyz() + (ns1.xyz() * (self.sg1 * self.ray)));
        let mut tg_f = self.nplan.crossed(&Vec3::from_points(&center, &self.pts1));
        let mut tg_l = self.nplan.crossed(&Vec3::from_points(&center, &self.pts2));
        if self.choix % 2 == 1 {
            tg_f.reverse();
            tg_l.reverse();
        }
        Ok((tg_f, tg_l, nm_f, nm_l))
    }

    pub fn twist_on_s1(&self) -> Result<bool> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_EvolRad::TwistOnS1"));
        }
        Ok(self.tg1.dot(&self.nplan) < 0.0)
    }

    pub fn twist_on_s2(&self) -> Result<bool> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_EvolRad::TwistOnS2"));
        }
        Ok(self.tg2.dot(&self.nplan) < 0.0)
    }

    pub fn section_circ(&mut self, param: f64, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(f64, f64, Circ)> {
        let mut x = Vector::new(1, 4);
        x[1] = u1;
        x[2] = v1;
        x[3] = u2;
        x[4] = v2;
        let prm = param;
        self.compute_values(&x, 0, true, prm)?;
        let mut ns1 = self.nsurf1;
        let mut np = self.nplan;
        let mut norm1 = self.nplan.crossed(&ns1).magnitude();
        if norm1 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm1 = 1.0;
        }
        ns1 = linear2(self.nplan.dot(&ns1) / norm1, self.nplan, -1.0 / norm1, ns1);
        let mut center = Pnt::default();
        center.set_xyz(self.pts1.xyz() + (ns1.xyz() * (self.sg1 * self.ray)));
        // ns1 is oriented from the center to pts1
        if self.sg1 > 0.0 {
            ns1.reverse();
        }
        if self.choix % 2 != 0 {
            np.reverse();
        }
        let mut c = Circ::default();
        c.set_radius(self.ray.abs())?;
        c.set_position(Ax2::new(center, Dir::from_vec(np)?, Dir::from_vec(ns1)?)?);
        let pdeb = 0.0;
        let mut pfin = elclib::circle_parameter(c.position(), &self.pts2);
        // Test of negative and almost null angles : Single Case
        if pfin > 1.5 * PI {
            np.reverse();
            c.set_position(Ax2::new(center, Dir::from_vec(np)?, Dir::from_vec(ns1)?)?);
            pfin = elclib::circle_parameter(c.position(), &self.pts2);
        }
        if pfin < precision::p_confusion() {
            pfin += precision::p_confusion();
        }
        Ok((pdeb, pfin, c))
    }

    pub fn point_on_s1(&self) -> Pnt {
        self.pts1
    }

    pub fn point_on_s2(&self) -> Pnt {
        self.pts2
    }

    pub fn is_tangency_point(&self) -> bool {
        self.istangent
    }

    pub fn tangent_on_s1(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_EvolRad::TangentOnS1"));
        }
        Ok(self.tg1)
    }

    pub fn tangent_on_s2(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_EvolRad::TangentOnS2"));
        }
        Ok(self.tg2)
    }

    pub fn tangent_2d_on_s1(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_EvolRad::Tangent2dOnS1"));
        }
        Ok(self.tg12d)
    }

    pub fn tangent_2d_on_s2(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_EvolRad::Tangent2dOnS2"));
        }
        Ok(self.tg22d)
    }

    pub fn is_rational(&self) -> bool {
        self.my_s_shape == SectionShape::Rational || self.my_s_shape == SectionShape::QuasiAngular
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Ok(self.lengthmax)
    }

    pub fn get_minimal_weight(&self, weights: &mut [f64]) -> Result<()> {
        get_minimal_weights(self.my_s_shape, self.my_t_conv, self.minang, self.maxang, weights)?;
        Ok(())
    }

    pub fn nb_intervals(&self, s: GeomAbsShape) -> Result<i32> {
        let nb_int_courbe = self.curv.nb_intervals(next_shape(s))?;
        let nb_int_loi = self.fevol.nb_intervals(s)?;
        if nb_int_loi == 1 {
            return Ok(nb_int_courbe);
        }
        let mut int_c = vec![0.0; (nb_int_courbe + 1) as usize];
        let mut int_l = vec![0.0; (nb_int_loi + 1) as usize];
        let mut inter: Vec<f64> = Vec::new();
        copy_into(&mut int_c, &self.curv.intervals(next_shape(s))?);
        self.fevol.intervals(&mut int_l, s)?;
        merge_intervals(&int_c, &int_l, &mut inter);
        Ok((inter.len() as i32) - 1)
    }

    pub fn intervals(&self, t: &mut [f64], s: GeomAbsShape) -> Result<()> {
        let nb_int_courbe = self.curv.nb_intervals(next_shape(s))?;
        let nb_int_loi = self.fevol.nb_intervals(s)?;
        if nb_int_loi == 1 {
            copy_into(t, &self.curv.intervals(next_shape(s))?);
        } else {
            let mut int_c = vec![0.0; (nb_int_courbe + 1) as usize];
            let mut int_l = vec![0.0; (nb_int_loi + 1) as usize];
            let mut inter: Vec<f64> = Vec::new();
            copy_into(&mut int_c, &self.curv.intervals(next_shape(s))?);
            self.fevol.intervals(&mut int_l, s)?;
            merge_intervals(&int_c, &int_l, &mut inter);
            for ii in 1..=(inter.len() as i32) {
                t[(ii - 1) as usize] = inter[(ii - 1) as usize];
            }
        }
        Ok(())
    }

    pub fn get_shape(&mut self) -> Result<(i32, i32, i32, i32)> {
        let nb_poles: i32;
        let nb_knots: i32;
        let degree: i32;
        let nb_poles2d = 2;
        (nb_poles, nb_knots, degree, self.my_t_conv) = get_shape(self.my_s_shape, self.maxang, self.my_t_conv);
        Ok((nb_poles, nb_knots, degree, nb_poles2d))
    }

    pub fn get_tolerance_uv(
        &self,
        bound_tol: f64,
        surf_tol: f64,
        angle_tol: f64,
        tol3d: &mut Vector,
        tol1d: &mut Vector,
    ) -> Result<()> {
        let low = tol3d.lower();
        let up = tol3d.upper();
        // a radius is subtracted
        let rayon = self.lengthmin / self.maxang;
        let tol = geom_fill_circle::get_tolerance(self.my_t_conv, self.maxang, rayon, angle_tol, surf_tol)?;
        tol1d.init(surf_tol);
        tol3d.init(surf_tol);
        tol3d[up - 1] = std_min(tol, surf_tol);
        tol3d[low + 1] = tol3d[up - 1];
        tol3d[up] = std_min(tol, bound_tol);
        tol3d[low] = tol3d[up];
        Ok(())
    }

    pub fn knots(&mut self, t_knots: &mut [f64]) -> Result<()> {
        geom_fill_circle::knots(self.my_t_conv, t_knots);
        Ok(())
    }

    pub fn mults(&mut self, t_mults: &mut [i32]) -> Result<()> {
        geom_fill_circle::mults(self.my_t_conv, t_mults);
        Ok(())
    }

    pub fn section_d0(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weights: &mut [f64],
    ) -> Result<()> {
        let mut x = Vector::new(1, 4);
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        (x[1], x[2]) = p.parameters_on_s1()?;
        (x[3], x[4]) = p.parameters_on_s2()?;
        // Calculation and storage of distmin
        self.compute_values(&x, 0, true, prm)?;
        self.distmin = std_min(self.distmin, self.pts1.distance(&self.pts2));
        // ns1, ns2, np are copied locally to avoid crashing the fields !
        let mut ns1 = self.nsurf1;
        let mut ns2 = self.nsurf2;
        let mut np = self.nplan;
        poles2d[0].set_coord(x[1], x[2]);
        poles2d[poles2d.len() - 1].set_coord(x[3], x[4]);
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts1;
            poles[upp] = self.pts2;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            return Ok(());
        }
        let mut norm1 = self.nplan.crossed(&ns1).magnitude();
        let mut norm2 = self.nplan.crossed(&ns2).magnitude();
        if norm1 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm1 = 1.0;
        }
        if norm2 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm2 = 1.0;
        }
        ns1 = linear2(self.nplan.dot(&ns1) / norm1, self.nplan, -1.0 / norm1, ns1);
        ns2 = linear2(self.nplan.dot(&ns2) / norm2, self.nplan, -1.0 / norm2, ns2);
        let mut center = Pnt::default();
        center.set_xyz(self.pts1.xyz() + (ns1.xyz() * (self.sg1 * self.ray)));
        // ns1 (resp. ns2) is oriented from center to pts1 (resp. pts2),
        // and the trihedron ns1,ns2,nplan is made direct.
        if self.sg1 > 0.0 {
            ns1.reverse();
        }
        if self.sg2 > 0.0 {
            ns2.reverse();
        }
        if self.choix % 2 != 0 {
            np.reverse();
        }
        geom_fill_circle::get_circle(
            self.my_t_conv,
            &ns1,
            &ns2,
            &np,
            &self.pts1,
            &self.pts2,
            self.ray.abs(),
            &center,
            poles,
            weights,
        )?;
        Ok(())
    }

    pub fn section_d1(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        d_poles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        d_poles2d: &mut [Vec2d],
        weights: &mut [f64],
        d_weights: &mut [f64],
    ) -> Result<bool> {
        let mut dnorm1w = Vec3::default();
        let mut dnorm2w = Vec3::default();
        let mut tgc = Vec3::default();
        let mut sol = Vector::new(1, 4);
        let mut secmember = Vector::new(1, 4);
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let mut istgt = true;
        (sol[1], sol[2]) = p.parameters_on_s1()?;
        (sol[3], sol[4]) = p.parameters_on_s2()?;
        // Calculation of equations
        self.compute_values(&sol, 1, true, prm)?;
        self.distmin = std_min(self.distmin, self.pts1.distance(&self.pts2));
        // ns1, ns2, np are copied locally to avoid crashing fields !
        let mut ns1 = self.nsurf1;
        let mut ns2 = self.nsurf2;
        let mut np = self.nplan;
        let mut dnp = self.dnplan;
        let mut rayprim = self.dray;
        if !self.pts1.is_equal(&self.pts2, 1.0e-4) {
            // Calculation of derived  Normal processing
            let resol = Gauss::new(&self.dedx, 1.0e-9)?;
            if resol.is_done() {
                resol.solve(&(-&self.dedt), &mut secmember)?;
                istgt = false;
            }
        }
        if istgt {
            let mut sing_rs = Svd::new(&self.dedx);
            if sing_rs.is_done() {
                sing_rs.solve(&(-&self.dedt), &mut secmember, 1.0e-6)?;
                istgt = false;
            }
        }
        if !istgt {
            self.tg1 = linear2(secmember[1], self.d1u1, secmember[2], self.d1v1);
            self.tg2 = linear2(secmember[3], self.d1u2, secmember[4], self.d1v2);
            dnorm1w = linear2_plus(secmember[1], self.dndu1, secmember[2], self.dndv1, self.dn1w);
            dnorm2w = linear2_plus(secmember[3], self.dndu2, secmember[4], self.dndv2, self.dn2w);
            istgt = false;
        }
        // Tops 2D
        poles2d[0].set_coord(sol[1], sol[2]);
        poles2d[poles2d.len() - 1].set_coord(sol[3], sol[4]);
        if !istgt {
            d_poles2d[0].set_coord(secmember[1], secmember[2]);
            d_poles2d[poles2d.len() - 1].set_coord(secmember[3], secmember[4]);
        }
        // the linear case is processed...
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts1;
            poles[upp] = self.pts2;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            if !istgt {
                d_poles[low] = self.tg1;
                d_poles[upp] = self.tg2;
                d_weights[low] = 0.0;
                d_weights[upp] = 0.0;
            }
            return Ok(!istgt);
        }
        // Case of the circle
        let mut norm1 = self.nplan.crossed(&ns1).magnitude();
        let mut norm2 = self.nplan.crossed(&ns2).magnitude();
        if norm1 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm1 = 1.0;
        }
        if norm2 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm2 = 1.0;
        }
        ns1 = linear2(self.nplan.dot(&ns1) / norm1, self.nplan, -1.0 / norm1, ns1);
        ns2 = linear2(self.nplan.dot(&ns2) / norm2, self.nplan, -1.0 / norm2, ns2);
        let mut center = Pnt::default();
        center.set_xyz(self.pts1.xyz() + (ns1.xyz() * (self.sg1 * self.ray)));
        if !istgt {
            tgc = linear2_plus(self.sg1 * self.ray, dnorm1w, self.sg1 * self.dray, ns1, self.tg1);
        }
        // ns1 is oriented from center to pts1, and  ns2 from center to pts2
        // and the trihedron ns1,ns2,nplan is made direct
        if self.sg1 > 0.0 {
            ns1.reverse();
            if !istgt {
                dnorm1w.reverse();
            }
        }
        if self.sg2 > 0.0 {
            ns2.reverse();
            if !istgt {
                dnorm2w.reverse();
            }
        }
        if self.choix % 2 != 0 {
            np.reverse();
            dnp.reverse();
        }
        if self.ray < 0.0 {
            // to avoid std::abs(dray) some lines below
            rayprim = -rayprim;
        }
        if !istgt {
            return geom_fill_circle::get_circle_d1(
                self.my_t_conv,
                &ns1,
                &ns2,
                &dnorm1w,
                &dnorm2w,
                &np,
                &dnp,
                &self.pts1,
                &self.pts2,
                &self.tg1,
                &self.tg2,
                self.ray.abs(),
                rayprim,
                &center,
                &tgc,
                poles,
                d_poles,
                weights,
                d_weights,
            );
        } else {
            geom_fill_circle::get_circle(
                self.my_t_conv,
                &ns1,
                &ns2,
                &np,
                &self.pts1,
                &self.pts2,
                self.ray.abs(),
                &center,
                poles,
                weights,
            )?;
            return Ok(false);
        }
    }

    pub fn section_d2(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        d_poles: &mut [Vec3],
        d2poles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        d_poles2d: &mut [Vec2d],
        d2poles2d: &mut [Vec2d],
        weights: &mut [f64],
        d_weights: &mut [f64],
        d2weights: &mut [f64],
    ) -> Result<bool> {
        let mut dnorm1w = Vec3::default();
        let mut dnorm2w = Vec3::default();
        let mut d2norm1w = Vec3::default();
        let mut d2norm2w = Vec3::default();
        let mut tgc = Vec3::default();
        let mut dtgc = Vec3::default();
        let mut dtg1 = Vec3::default();
        let mut dtg2 = Vec3::default();
        let mut x = Vector::new(1, 4);
        let mut sol = Vector::new(1, 4);
        let mut secmember = Vector::new(1, 4);
        let mut d2d_xd_sdt = Matrix::new(1, 4, 1, 4);
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let mut istgt = true;
        (x[1], x[2]) = p.parameters_on_s1()?;
        (x[3], x[4]) = p.parameters_on_s2()?;
        // Calculs des equations
        self.compute_values(&x, 2, true, prm)?;
        self.distmin = std_min(self.distmin, self.pts1.distance(&self.pts2));
        // ns1, ns2, np are copied locally to avoid crashing the fields
        let mut ns1 = self.nsurf1;
        let mut ns2 = self.nsurf2;
        let mut np = self.nplan;
        let mut dnp = self.dnplan;
        let mut d2np = self.d2nplan;
        let mut rayprim = self.dray;
        let mut raysecn = self.d2ray;
        if !self.pts1.is_equal(&self.pts2, 1.0e-4) {
            // Tolerance to precise
            let resol = Gauss::new(&self.dedx, 1.0e-9)?;
            // Calculation of derived Normal Processing
            if resol.is_done() {
                resol.solve(&(-&self.dedt), &mut sol)?;
                self.d2edx2.multiply(&sol, &mut d2d_xd_sdt);
                secmember = -&(&self.d2edt2 + &(&(&(&self.d2edxdt * 2.0) + &d2d_xd_sdt) * &sol));
                resol.solve_in_place(&mut secmember)?;
                istgt = false;
            }
        }
        if istgt {
            let mut sing_rs = Svd::new(&self.dedx);
            let mut vbis = Vector::new(1, 4);
            if sing_rs.is_done() {
                sing_rs.solve(&(-&self.dedt), &mut sol, 1.0e-6)?;
                self.d2edx2.multiply(&sol, &mut d2d_xd_sdt);
                vbis = -&(&self.d2edt2 + &(&(&(&self.d2edxdt * 2.0) + &d2d_xd_sdt) * &sol));
                sing_rs.solve(&vbis, &mut secmember, 1.0e-6)?;
                istgt = false;
            }
        }
        if !istgt {
            self.tg1 = linear2(sol[1], self.d1u1, sol[2], self.d1v1);
            self.tg2 = linear2(sol[3], self.d1u2, sol[4], self.d1v2);
            dnorm1w = linear2_plus(sol[1], self.dndu1, sol[2], self.dndv1, self.dn1w);
            dnorm2w = linear2_plus(sol[3], self.dndu2, sol[4], self.dndv2, self.dn2w);
            let mut temp = linear3(
                sol[1] * sol[1],
                self.d2u1,
                2.0 * sol[1] * sol[2],
                self.d2uv1,
                sol[2] * sol[2],
                self.d2v1,
            );
            dtg1 = linear2_plus(secmember[1], self.d1u1, secmember[2], self.d1v1, temp);
            temp = linear3(
                sol[3] * sol[3],
                self.d2u2,
                2.0 * sol[3] * sol[4],
                self.d2uv2,
                sol[4] * sol[4],
                self.d2v2,
            );
            dtg2 = linear2_plus(secmember[3], self.d1u2, secmember[4], self.d1v2, temp);
            temp = linear3(
                sol[1] * sol[1],
                self.d2ndu1,
                2.0 * sol[1] * sol[2],
                self.d2nduv1,
                sol[2] * sol[2],
                self.d2ndv1,
            );
            let mut tempbis = linear2_plus(2.0 * sol[1], self.d2ndtu1, 2.0 * sol[2], self.d2ndtv1, self.d2n1w);
            temp += tempbis;
            d2norm1w = linear2_plus(secmember[1], self.dndu1, secmember[2], self.dndv1, temp);
            temp = linear3(
                sol[3] * sol[3],
                self.d2ndu2,
                2.0 * sol[3] * sol[4],
                self.d2nduv2,
                sol[4] * sol[4],
                self.d2ndv2,
            );
            tempbis = linear2_plus(2.0 * sol[3], self.d2ndtu2, 2.0 * sol[4], self.d2ndtv2, self.d2n2w);
            temp += tempbis;
            d2norm2w = linear2_plus(secmember[3], self.dndu2, secmember[4], self.dndv2, temp);
        }
        // Tops 2d
        poles2d[0].set_coord(x[1], x[2]);
        poles2d[poles2d.len() - 1].set_coord(x[3], x[4]);
        if !istgt {
            d_poles2d[0].set_coord(sol[1], sol[2]);
            d_poles2d[poles2d.len() - 1].set_coord(sol[3], sol[4]);
            d2poles2d[0].set_coord(secmember[1], secmember[2]);
            d2poles2d[poles2d.len() - 1].set_coord(secmember[3], secmember[4]);
        }
        // the linear is processed...
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts1;
            poles[upp] = self.pts2;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            if !istgt {
                d_poles[low] = self.tg1;
                d_poles[upp] = self.tg2;
                d_poles[low] = dtg1;
                d_poles[upp] = dtg2;
                d_weights[low] = 0.0;
                d_weights[upp] = 0.0;
                d2weights[low] = 0.0;
                d2weights[upp] = 0.0;
            }
            return Ok(!istgt);
        }
        // Case of the circle
        let mut norm1 = self.nplan.crossed(&ns1).magnitude();
        let mut norm2 = self.nplan.crossed(&ns2).magnitude();
        if norm1 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm1 = 1.0;
        }
        if norm2 < 1.0e-15 {
            // Unsatisfactory, but it is not necessary to stop
            norm2 = 1.0;
        }
        ns1 = linear2(self.nplan.dot(&ns1) / norm1, self.nplan, -1.0 / norm1, ns1);
        ns2 = linear2(self.nplan.dot(&ns2) / norm2, self.nplan, -1.0 / norm2, ns2);
        let mut center = Pnt::default();
        center.set_xyz(self.pts1.xyz() + (ns1.xyz() * (self.sg1 * self.ray)));
        if !istgt {
            tgc = linear2_plus(self.sg1 * self.ray, dnorm1w, self.sg1 * self.dray, ns1, self.tg1);
            dtgc = linear3(
                self.sg1 * self.ray,
                d2norm1w,
                2.0 * self.sg1 * self.dray,
                dnorm1w,
                self.sg1 * self.d2ray,
                ns1,
            );
            dtgc += dtg1;
        }
        // ns1 is oriented from the center to pts1, and ns2 from the center to pts2
        // and the trihedron ns1,ns2,nplan is made direct
        if self.sg1 > 0.0 {
            ns1.reverse();
            if !istgt {
                dnorm1w.reverse();
                d2norm1w.reverse();
            }
        }
        if self.sg2 > 0.0 {
            ns2.reverse();
            if !istgt {
                dnorm2w.reverse();
                d2norm2w.reverse();
            }
        }
        if self.choix % 2 != 0 {
            np.reverse();
            dnp.reverse();
            d2np.reverse();
        }
        if self.ray < 0.0 {
            // to avoid std::abs(dray) several lines below
            rayprim = -rayprim;
            raysecn = -raysecn;
        }
        if !istgt {
            return geom_fill_circle::get_circle_d2(
                self.my_t_conv,
                &ns1,
                &ns2,
                &dnorm1w,
                &dnorm2w,
                &d2norm1w,
                &d2norm2w,
                &np,
                &dnp,
                &d2np,
                &self.pts1,
                &self.pts2,
                &self.tg1,
                &self.tg2,
                &dtg1,
                &dtg2,
                self.ray.abs(),
                rayprim,
                raysecn,
                &center,
                &tgc,
                &dtgc,
                poles,
                d_poles,
                d2poles,
                weights,
                d_weights,
                d2weights,
            );
        } else {
            geom_fill_circle::get_circle(
                self.my_t_conv,
                &ns1,
                &ns2,
                &self.nplan,
                &self.pts1,
                &self.pts2,
                self.ray.abs(),
                &center,
                poles,
                weights,
            )?;
            return Ok(false);
        }
    }

    pub fn resolution(&self, ic2d: i32, tol: f64) -> Result<(f64, f64)> {
        let tol_u: f64;
        let tol_v: f64;
        if ic2d == 1 {
            tol_u = self.surf1.u_resolution(tol)?;
            tol_v = self.surf1.v_resolution(tol)?;
        } else {
            tol_u = self.surf2.u_resolution(tol)?;
            tol_v = self.surf2.v_resolution(tol)?;
        }
        Ok((tol_u, tol_v))
    }

    /// `Blend_Function::NbVariables`.
    pub fn nb_variables(&self) -> i32 {
        4
    }

    /// `Blend_Function::Pnt1`.
    pub fn pnt1(&self) -> Pnt {
        self.point_on_s1()
    }

    /// `Blend_Function::Pnt2`.
    pub fn pnt2(&self) -> Pnt {
        self.point_on_s2()
    }
}

crate::blend_function_set!(BlendFuncEvolRad);
crate::blend_app_function!(BlendFuncEvolRad);
crate::blend_function!(BlendFuncEvolRad);
