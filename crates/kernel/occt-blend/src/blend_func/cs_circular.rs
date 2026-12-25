// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_CSCircular`. A circular section between a curve and a surface.

use std::f64::consts::PI;

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_convert::ParameterisationType;
use occt_geom::Shape as GeomAbsShape;
use occt_geomfill::law::{LawFunc, LawFunction};
use occt_gp::{elclib, precision, Ax2, Circ, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Vector};

use crate::blend::BlendPoint;
use crate::blend_func::{geom_fill_circle, get_minimal_weights, get_shape, next_shape, SectionShape};
use crate::error::{Error, Result};
use crate::linear::{copy_into, linear1_plus, linear2, linear2_plus, linear3, linear3_plus, std_min};

/// A circular section between a curve and a surface.
pub struct BlendFuncCSCircular {
    surf: SurfaceAdaptor,
    curv: CurveAdaptor,
    guide: CurveAdaptor,
    law: LawFunc,
    pts: Pnt,
    ptc: Pnt,
    pt2d: Pnt2d,
    prmc: f64,
    dprmc: f64,
    istangent: bool,
    tgs: Vec3,
    tg2d: Vec2d,
    tgc: Vec3,
    ray: f64,
    choix: i32,
    d1gui: Vec3,
    d2gui: Vec3,
    nplan: Vec3,
    normtg: f64,
    maxang: f64,
    minang: f64,
    my_s_shape: SectionShape,
    my_t_conv: ParameterisationType,
    error: Option<Error>,
}

impl BlendFuncCSCircular {
    pub fn new(s: SurfaceAdaptor, c: CurveAdaptor, c_guide: CurveAdaptor, l: LawFunc) -> Self {
        Self {
            surf: s.clone(),
            curv: c.clone(),
            guide: c_guide.clone(),
            law: l.clone(),
            pts: Pnt::default(),
            ptc: Pnt::default(),
            pt2d: Pnt2d::default(),
            prmc: 0.0,
            dprmc: 0.0,
            istangent: true,
            tgs: Vec3::default(),
            tg2d: Vec2d::default(),
            tgc: Vec3::default(),
            ray: 0.0,
            choix: 0,
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            nplan: Vec3::default(),
            normtg: 0.0,
            maxang: f64::MIN,
            minang: f64::MAX,
            my_s_shape: SectionShape::Rational,
            my_t_conv: ParameterisationType::TgtThetaOver2,
            error: None,
        }
    }

    pub fn nb_variables(&self) -> i32 {
        2
    }

    pub fn nb_equations(&self) -> i32 {
        2
    }

    pub fn set(&mut self, radius: f64, choix: i32) {
        self.choix = choix;
        match choix {
            3 | 4 => {
                self.ray = radius.abs();
            }
            _ => {
                self.ray = -radius.abs();
            }
        }
    }

    pub fn set_section_shape(&mut self, type_section: SectionShape) {
        self.my_s_shape = type_section;
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        let r = self.guide.d2(param)?;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        (self.prmc, self.dprmc) = self.law.d1(param)?;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        Ok(())
    }

    pub fn set_bounds(&mut self, _a0: f64, _a1: f64) -> Result<()> {
        Err(Error::NotImplemented("BlendFunc_CSCircular::Set"))
    }

    pub fn get_tolerance(&self, tolerance: &mut Vector, tol: f64) -> Result<()> {
        tolerance[1] = self.surf.u_resolution(tol)?;
        tolerance[2] = self.surf.v_resolution(tol)?;
        Ok(())
    }

    pub fn get_bounds(&self, inf_bound: &mut Vector, sup_bound: &mut Vector) -> Result<()> {
        inf_bound[1] = self.surf.first_u_parameter();
        inf_bound[2] = self.surf.first_v_parameter();
        sup_bound[1] = self.surf.last_u_parameter();
        sup_bound[2] = self.surf.last_v_parameter();
        if !precision::is_infinite(inf_bound[1]) && !precision::is_infinite(sup_bound[1]) {
            let range = sup_bound[1] - inf_bound[1];
            inf_bound[1] -= range;
            sup_bound[1] += range;
        }
        if !precision::is_infinite(inf_bound[2]) && !precision::is_infinite(sup_bound[2]) {
            let range = sup_bound[2] - inf_bound[2];
            inf_bound[2] -= range;
            sup_bound[2] += range;
        }
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut valsol = Vector::new(1, 2);
        let mut secmember = Vector::new(1, 2);
        let mut gradsol = Matrix::new(1, 2, 1, 2);
        self.values(sol, &mut valsol, &mut gradsol)?;
        if valsol[1].abs() <= tol && valsol[2].abs() <= tol * tol {
            // Calcul des tangentes
            self.pt2d = Pnt2d::new(sol[1], sol[2]);
            let r = self.surf.d1(sol[1], sol[2])?;
            self.pts = r.p;
            let d1u1 = r.d1u;
            let d1v1 = r.d1v;
            let r = self.curv.d2(self.prmc)?;
            self.ptc = r.p;
            let d1c = r.d1;
            let dnplan = linear2(
                1.0 / self.normtg,
                self.d2gui,
                -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
                self.nplan,
            );
            let mut ns = d1u1.crossed(&d1v1);
            let ncrossns = self.nplan.crossed(&ns);
            let ndotns = self.nplan.dot(&ns);
            let mut norm = ncrossns.magnitude();
            if norm < 1.0e-15 {
                norm = 1.0;
            }
            let mut temp = Vec3::default();
            temp.set_xyz(self.pts.xyz() - self.ptc.xyz());
            secmember[1] = self.dprmc * (self.nplan.dot(&d1c)) - dnplan.dot(&temp);
            let grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
            temp = linear3(
                self.ray / norm * (dnplan.dot(&ns) - grosterme * ndotns),
                self.nplan,
                self.ray * ndotns / norm,
                dnplan,
                self.ray * grosterme / norm,
                ns,
            );
            temp -= d1c * self.dprmc;
            ns = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
            let resul = linear1_plus(self.ray, ns, Vec3::from_points(&self.ptc, &self.pts));
            secmember[2] = -2.0 * (resul.dot(&temp));
            let resol = Gauss::new(&gradsol, 1.0e-20)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.tgs = linear2(secmember[1], d1u1, secmember[2], d1v1);
                self.tgc = d1c * self.dprmc;
                self.tg2d.set_coord(secmember[1], secmember[2]);
                self.istangent = false;
            } else {
                self.istangent = true;
            }
            // mise a jour de maxang
            if self.ray > 0.0 {
                ns.reverse();
            }
            let nc = -resul.normalized()?;
            let cosa = ns.dot(&nc);
            let mut sina = self.nplan.dot(&ns.crossed(&nc));
            if self.choix % 2 != 0 {
                // nplan est change en -nplan
                sina = -sina;
            }
            let mut angle = cosa.acos();
            if sina < 0.0 {
                angle = 2.0 * PI - angle;
            }
            if angle > self.maxang {
                self.maxang = angle;
            }
            if angle < self.minang {
                self.minang = angle;
            }
            return Ok(true);
        }
        self.istangent = true;
        Ok(false)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.surf.d1(x[1], x[2])?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let r = self.curv.d1(self.prmc)?;
        self.ptc = r.p;
        f[1] = self.nplan.xyz().dot(self.pts.xyz() - self.ptc.xyz());
        let mut ns = d1u1.crossed(&d1v1);
        let mut norm = self.nplan.crossed(&ns).magnitude();
        if norm < 1.0e-15 {
            norm = 1.0;
        }
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let vref = linear1_plus(self.ray, ns, Vec3::from_points(&self.ptc, &self.pts));
        f[2] = vref.square_magnitude() - self.ray * self.ray;
        self.pt2d = Pnt2d::new(x[1], x[2]);
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf.d2(x[1], x[2])?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let d2u1 = r.d2u;
        let d2v1 = r.d2v;
        let d2uv1 = r.d2uv;
        let r = self.curv.d1(self.prmc)?;
        self.ptc = r.p;
        d[(1, 1)] = self.nplan.dot(&d1u1);
        d[(1, 2)] = self.nplan.dot(&d1v1);
        let ns = d1u1.crossed(&d1v1);
        let ncrossns = self.nplan.crossed(&ns);
        let mut norm = ncrossns.magnitude();
        if norm < 1.0e-15 {
            norm = 1.0;
        }
        let ndotns = self.nplan.dot(&ns);
        let nsov = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let vref = linear1_plus(self.ray, nsov, Vec3::from_points(&self.ptc, &self.pts));
        // Derivee par rapport a u de Ps + ray*ns
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        let mut resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1u1,
        );
        d[(2, 1)] = 2.0 * (resul.dot(&vref));
        // Derivee par rapport a v
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1v1,
        );
        d[(2, 2)] = 2.0 * (resul.dot(&vref));
        self.pt2d = Pnt2d::new(x[1], x[2]);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf.d2(x[1], x[2])?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let d2u1 = r.d2u;
        let d2v1 = r.d2v;
        let d2uv1 = r.d2uv;
        let r = self.curv.d1(self.prmc)?;
        self.ptc = r.p;
        let ns = d1u1.crossed(&d1v1);
        let ncrossns = self.nplan.crossed(&ns);
        let mut norm = ncrossns.magnitude();
        if norm < 1.0e-15 {
            norm = 1.0;
        }
        let ndotns = self.nplan.dot(&ns);
        let nsov = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
        let vref = linear1_plus(self.ray, nsov, Vec3::from_points(&self.ptc, &self.pts));
        f[1] = self.nplan.xyz().dot(self.pts.xyz() - self.ptc.xyz());
        f[2] = vref.square_magnitude() - self.ray * self.ray;
        d[(1, 1)] = self.nplan.dot(&d1u1);
        d[(1, 2)] = self.nplan.dot(&d1v1);
        // Derivee par rapport a u
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        let mut resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1u1,
        );
        d[(2, 1)] = 2.0 * (resul.dot(&vref));
        // Derivee par rapport a v
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
        resul = linear3_plus(
            -self.ray / norm * (grosterme * ndotns - self.nplan.dot(&temp)),
            self.nplan,
            self.ray * grosterme / norm,
            ns,
            -self.ray / norm,
            temp,
            d1v1,
        );
        d[(2, 2)] = 2.0 * (resul.dot(&vref));
        self.pt2d = Pnt2d::new(x[1], x[2]);
        Ok(true)
    }

    pub fn point_on_s(&self) -> Pnt {
        self.pts
    }

    pub fn point_on_c(&self) -> Pnt {
        self.ptc
    }

    pub fn pnt2d(&self) -> Pnt2d {
        self.pt2d
    }

    pub fn parameter_on_c(&self) -> f64 {
        self.prmc
    }

    pub fn is_tangency_point(&self) -> bool {
        self.istangent
    }

    pub fn tangent_on_s(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_CSCircular::TangentOnS"));
        }
        Ok(self.tgs)
    }

    pub fn tangent_on_c(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_CSCircular::TangentOnC"));
        }
        Ok(self.tgc)
    }

    pub fn tangent_2d(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_CSCircular::Tangent2d"));
        }
        Ok(self.tg2d)
    }

    pub fn tangent(&self, u: f64, v: f64) -> Result<(Vec3, Vec3)> {
        let r = self.surf.d1(u, v)?;
        let d1u = r.d1u;
        let d1v = r.d1v;
        let mut ns = d1u.crossed(&d1v);
        let nm_s = ns;
        let norm = self.nplan.crossed(&ns).magnitude();
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        if self.ray > 0.0 {
            ns.reverse();
        }
        let mut tg_s = self.nplan.crossed(&ns);
        if self.choix % 2 == 1 {
            tg_s.reverse();
        }
        Ok((tg_s, nm_s))
    }

    pub fn section_circ(&mut self, param: f64, u: f64, v: f64, w: f64) -> Result<(f64, f64, Circ)> {
        //,temp;
        let r = self.guide.d1(param)?;
        self.d1gui = r.d1;
        self.nplan = self.d1gui.normalized()?;
        let r = self.surf.d1(u, v)?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        self.ptc = self.curv.value(w)?;
        let mut ns = d1u1.crossed(&d1v1);
        let norm = self.nplan.crossed(&ns).magnitude();
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let mut center = Pnt::default();
        center.set_xyz(self.pts.xyz() + (ns.xyz() * self.ray));
        let mut c = Circ::default();
        c.set_radius(self.ray.abs())?;
        if self.ray > 0.0 {
            ns.reverse();
        }
        if self.choix % 2 == 0 {
            c.set_position(Ax2::new(center, Dir::from_vec(self.nplan)?, Dir::from_vec(ns)?)?);
        } else {
            c.set_position(Ax2::new(
                center,
                Dir::from_vec(self.nplan.reversed())?,
                Dir::from_vec(ns)?,
            )?);
        }
        let pdeb = 0.0;
        let pfin = elclib::circle_parameter(c.position(), &self.ptc);
        Ok((pdeb, pfin, c))
    }

    pub fn section_d2(
        &mut self,
        _p: &BlendPoint,
        _poles: &mut [Pnt],
        _d_poles: &mut [Vec3],
        _d2poles: &mut [Vec3],
        _poles2d: &mut [Pnt2d],
        _d_poles2d: &mut [Vec2d],
        _d2poles2d: &mut [Vec2d],
        _weigths: &mut [f64],
        _d_weigths: &mut [f64],
        _d2weigths: &mut [f64],
    ) -> Result<bool> {
        Ok(false)
    }

    pub fn get_section(
        &mut self,
        param: f64,
        u: f64,
        v: f64,
        _a3: f64,
        tab_p: &mut [Pnt],
        tab_v: &mut [Vec3],
    ) -> Result<bool> {
        let nb_point = tab_p.len() as i32;
        if nb_point != (tab_v.len() as i32) || nb_point < 2 {
            return Err(Error::Failure("BlendFunc_CSCircular::GetSection"));
        }
        let lowp = 1;
        let lowv = 1;
        //,d1u2,d1v2;
        let mut angle = 0.0;
        let mut dangle = 0.0;
        let mut sol = Vector::new(1, 2);
        let mut valsol = Vector::new(1, 2);
        let mut secmember = Vector::new(1, 2);
        let mut gradsol = Matrix::new(1, 2, 1, 2);
        self.set_param(param)?;
        let mut dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        let r = self.curv.d2(self.prmc)?;
        self.ptc = r.p;
        let d1c = r.d1;
        let r = self.surf.d2(u, v)?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let d2u1 = r.d2u;
        let d2v1 = r.d2v;
        let d2uv1 = r.d2uv;
        let mut ns = d1u1.crossed(&d1v1);
        let ncrossns = self.nplan.crossed(&ns);
        let ndotns = self.nplan.dot(&ns);
        let mut norm = ncrossns.magnitude();
        let mut temp = Vec3::default();
        temp.set_xyz(self.pts.xyz() - self.ptc.xyz());
        secmember[1] = self.dprmc * (self.nplan.dot(&d1c)) - dnplan.dot(&temp);
        let mut ns2 = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
        // Derivee de n1 par rapport a w (param sur ligne guide)
        let mut grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
        let mut dnw = linear3(
            (dnplan.dot(&ns) - grosterme * ndotns) / norm,
            self.nplan,
            ndotns / norm,
            dnplan,
            grosterme / norm,
            ns,
        );
        temp = linear2(self.ray, dnw, -self.dprmc, d1c);
        let resul = linear1_plus(self.ray, ns2, Vec3::from_points(&self.ptc, &self.pts));
        secmember[2] = -2.0 * (resul.dot(&temp));
        sol[1] = u;
        sol[2] = v;
        self.values(&sol, &mut valsol, &mut gradsol)?;
        let resol = Gauss::new(&gradsol, 1.0e-20)?;
        if resol.is_done() {
            resol.solve_in_place(&mut secmember)?;
            self.tgs = linear2(secmember[1], d1u1, secmember[2], d1v1);
            self.tgc = d1c * self.dprmc;
            // Derivee de n1 par rapport a u1
            temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
            grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
            let resulu = linear3(
                -(grosterme * ndotns - self.nplan.dot(&temp)) / norm,
                self.nplan,
                grosterme / norm,
                ns,
                -1.0 / norm,
                temp,
            );
            // Derivee de n1 par rapport a v1
            temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
            grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
            let resulv = linear3(
                -(grosterme * ndotns - self.nplan.dot(&temp)) / norm,
                self.nplan,
                grosterme / norm,
                ns,
                -1.0 / norm,
                temp,
            );
            dnw = linear2_plus(secmember[1], resulu, secmember[2], resulv, dnw);
            ns = ns2;
            let mut dn2w = linear2_plus(self.ray, dnw, -1.0, self.tgc, self.tgs);
            norm = resul.magnitude();
            dn2w.divide(norm);
            ns2 = -resul.normalized()?;
            dn2w = linear2(ns2.dot(&dn2w), ns2, -1.0, dn2w);
            if self.ray > 0.0 {
                ns.reverse();
                dnw.reverse();
            }
            if self.choix % 2 != 0 {
                self.nplan.reverse();
                dnplan.reverse();
            }
            tab_p[(lowp - 1) as usize] = self.pts;
            tab_p[((lowp + nb_point) - 2) as usize] = self.ptc;
            tab_v[(lowv - 1) as usize] = self.tgs;
            tab_v[((lowv + nb_point) - 2) as usize] = self.tgc;
            let mut ncrn = Vec3::default();
            let mut dncrn = Vec3::default();
            let mut cosa: f64;
            let mut sina: f64;
            if nb_point > 2 {
                cosa = ns.dot(&ns2);
                sina = self.nplan.dot(&ns.crossed(&ns2));
                angle = cosa.acos();
                if sina < 0.0 {
                    angle = 2.0 * PI - angle;
                }
                dangle = -(dnw.dot(&ns2) + ns.dot(&dn2w)) / sina;
                ncrn = self.nplan.crossed(&ns);
                dncrn = dnplan.crossed(&ns).added(&self.nplan.crossed(&dnw));
            }
            let _i: i32;
            for i in 2..=nb_point - 1 {
                let lambda = f64::from(i - 1) / f64::from(nb_point - 1);
                cosa = (lambda * angle).cos();
                sina = (lambda * angle).sin();
                (tab_p[((lowp + i) - 2) as usize])
                    .set_xyz(self.pts.xyz() + ((ns.xyz() * (cosa - 1.0) + (ncrn.xyz() * sina)) * self.ray.abs()));
                temp = linear2(-sina, ns, cosa, ncrn);
                temp.multiply(lambda * dangle);
                temp += (dnw * (cosa - 1.0)).added(&(dncrn * sina));
                temp.multiply(self.ray.abs());
                temp += self.tgs;
                tab_v[((lowv + i) - 2) as usize] = temp;
            }
            return Ok(true);
        }
        Ok(false)
    }

    pub fn is_rational(&self) -> bool {
        self.my_s_shape == SectionShape::Rational || self.my_s_shape == SectionShape::QuasiAngular
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Ok(self.maxang * self.ray.abs())
    }

    pub fn get_minimal_weight(&self, weigths: &mut [f64]) -> Result<()> {
        get_minimal_weights(self.my_s_shape, self.my_t_conv, self.minang, self.maxang, weigths)?;
        Ok(())
    }

    pub fn nb_intervals(&self, s: GeomAbsShape) -> Result<i32> {
        Ok(self.curv.nb_intervals(next_shape(s))?)
    }

    pub fn intervals(&self, t: &mut [f64], s: GeomAbsShape) -> Result<()> {
        copy_into(t, &self.curv.intervals(next_shape(s))?);
        Ok(())
    }

    pub fn get_shape(&mut self) -> Result<(i32, i32, i32, i32)> {
        let nb_poles: i32;
        let nb_knots: i32;
        let degree: i32;
        let nb_poles2d = 1;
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
        let tol = geom_fill_circle::get_tolerance(self.my_t_conv, self.minang, self.ray, angle_tol, surf_tol)?;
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
        //,d1;
        //,temp,np2;
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        self.set_param(prm)?;
        let (u1, v1) = p.parameters_on_s()?;
        let r = self.surf.d1(u1, v1)?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        self.ptc = self.curv.value(self.prmc)?;
        poles2d[0].set_coord(u1, v1);
        // Cas Linear
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts;
            poles[upp] = self.ptc;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            return Ok(());
        }
        let mut ns = d1u1.crossed(&d1v1);
        let norm = self.nplan.crossed(&ns).magnitude();
        ns = linear2(self.nplan.dot(&ns) / norm, self.nplan, -1.0 / norm, ns);
        let mut center = Pnt::default();
        center.set_xyz(self.pts.xyz() + (ns.xyz() * self.ray));
        let ns2 = Vec3::from_points(&center, &self.ptc).normalized()?;
        if self.ray > 0.0 {
            ns.reverse();
        }
        if self.choix % 2 != 0 {
            self.nplan.reverse();
        }
        geom_fill_circle::get_circle(
            self.my_t_conv,
            &ns,
            &ns2,
            &self.nplan,
            &self.pts,
            &self.ptc,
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
        //,np2,dnp2;
        let mut dn2w = Vec3::default();
        let mut tgct = Vec3::default();
        let mut sol = Vector::new(1, 2);
        let mut valsol = Vector::new(1, 2);
        let mut secmember = Vector::new(1, 2);
        let mut gradsol = Matrix::new(1, 2, 1, 2);
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let istgt: bool;
        self.set_param(prm)?;
        let mut dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        let r = self.curv.d2(self.prmc)?;
        self.ptc = r.p;
        let d1 = r.d1;
        (sol[1], sol[2]) = p.parameters_on_s()?;
        let r = self.surf.d2(sol[1], sol[2])?;
        self.pts = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let d2u1 = r.d2u;
        let d2v1 = r.d2v;
        let d2uv1 = r.d2uv;
        let mut ns = d1u1.crossed(&d1v1);
        let ncrossns = self.nplan.crossed(&ns);
        let ndotns = self.nplan.dot(&ns);
        let mut norm = ncrossns.magnitude();
        let mut ns2 = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
        let mut temp = Vec3::default();
        temp.set_xyz(self.pts.xyz() - self.ptc.xyz());
        secmember[1] = self.dprmc * (self.nplan.dot(&d1)) - dnplan.dot(&temp);
        // Derivee de n1 par rapport a w
        let mut grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
        let mut dnw = linear3(
            (dnplan.dot(&ns) - grosterme * ndotns) / norm,
            self.nplan,
            ndotns / norm,
            dnplan,
            grosterme / norm,
            ns,
        );
        temp = linear2(self.ray, dnw, -self.dprmc, d1);
        let resul = linear1_plus(self.ray, ns2, Vec3::from_points(&self.ptc, &self.pts));
        secmember[2] = -2.0 * (resul.dot(&temp));
        self.values(&sol, &mut valsol, &mut gradsol)?;
        let resol = Gauss::new(&gradsol, 1.0e-20)?;
        if resol.is_done() {
            resol.solve_in_place(&mut secmember)?;
            self.tgs = linear2(secmember[1], d1u1, secmember[2], d1v1);
            self.tgc = d1 * self.dprmc;
            // Derivee de n1 par rapport a u1
            temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
            grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
            let resulu = linear3(
                -(grosterme * ndotns - self.nplan.dot(&temp)) / norm,
                self.nplan,
                grosterme / norm,
                ns,
                -1.0 / norm,
                temp,
            );
            // Derivee de n1 par rapport a v1
            temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
            grosterme = ncrossns.dot(&self.nplan.crossed(&temp)) / norm / norm;
            let resulv = linear3(
                -(grosterme * ndotns - self.nplan.dot(&temp)) / norm,
                self.nplan,
                grosterme / norm,
                ns,
                -1.0 / norm,
                temp,
            );
            dnw = linear2_plus(secmember[1], resulu, secmember[2], resulv, dnw);
            ns = ns2;
            dn2w = linear2_plus(self.ray, dnw, -1.0, self.tgc, self.tgs);
            norm = resul.magnitude();
            dn2w.divide(norm);
            ns2 = -resul.normalized()?;
            dn2w = linear2(ns2.dot(&dn2w), ns2, -1.0, dn2w);
            istgt = false;
        } else {
            ns = linear2(ndotns / norm, self.nplan, -1.0 / norm, ns);
            ns2 = -resul.normalized()?;
            istgt = true;
        }
        // Les poles 2d
        poles2d[0].set_coord(sol[1], sol[2]);
        if !istgt {
            d_poles2d[0].set_coord(secmember[1], secmember[2]);
        }
        if self.my_s_shape == SectionShape::Linear {
            poles[low] = self.pts;
            poles[upp] = self.ptc;
            weights[low] = 1.0;
            weights[upp] = 1.0;
            if !istgt {
                d_poles[low] = self.tgs;
                d_poles[upp] = self.tgc;
                d_weights[low] = 0.0;
                d_weights[upp] = 0.0;
            }
            return Ok(!istgt);
        }
        // Cas du cercle
        let mut center = Pnt::default();
        center.set_xyz(self.pts.xyz() + (ns.xyz() * self.ray));
        if !istgt {
            tgct = self.tgs.added(&(dnw * self.ray));
        }
        if self.ray > 0.0 {
            ns.reverse();
            if !istgt {
                dnw.reverse();
            }
        }
        if self.choix % 2 != 0 {
            self.nplan.reverse();
            dnplan.reverse();
        }
        if !istgt {
            return geom_fill_circle::get_circle_d1(
                self.my_t_conv,
                &ns,
                &ns2,
                &dnw,
                &dn2w,
                &self.nplan,
                &dnplan,
                &self.pts,
                &self.ptc,
                &self.tgs,
                &self.tgc,
                self.ray.abs(),
                0.0,
                &center,
                &tgct,
                poles,
                d_poles,
                weights,
                d_weights,
            );
        } else {
            geom_fill_circle::get_circle(
                self.my_t_conv,
                &ns,
                &ns2,
                &self.nplan,
                &self.pts,
                &self.ptc,
                self.ray.abs(),
                &center,
                poles,
                weights,
            )?;
            return Ok(false);
        }
    }

    pub fn resolution(&self, _a0: i32, tol: f64) -> Result<(f64, f64)> {
        let tol_u = self.surf.u_resolution(tol)?;
        let tol_v = self.surf.v_resolution(tol)?;
        Ok((tol_u, tol_v))
    }

    /// `Blend_CSFunction::Pnt1`.
    pub fn pnt1(&self) -> Pnt {
        self.point_on_c()
    }

    /// `Blend_CSFunction::Pnt2`.
    pub fn pnt2(&self) -> Pnt {
        self.point_on_s()
    }

    /// `Blend_CSFunction::GetMinimalDistance`.
    pub fn get_minimal_distance(&self) -> Result<f64> {
        Err(Error::NotImplemented("Blend_CSFunction::GetMinimalDistance"))
    }
}

crate::blend_function_set!(BlendFuncCSCircular);
crate::blend_app_function!(BlendFuncCSCircular);
crate::blend_cs_function!(BlendFuncCSCircular);
