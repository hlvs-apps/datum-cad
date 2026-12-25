// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_Ruled`. A ruled surface between two surfaces.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::Shape as GeomAbsShape;
use occt_gp::{precision, Ax1, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Vector};

use crate::blend::BlendPoint;
use crate::blend_func::next_shape;
use crate::error::{Error, Result};
use crate::linear::{copy_into, linear2, linear3};

/// A ruled surface between two surfaces.
pub struct BlendFuncRuled {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    curv: CurveAdaptor,
    pts1: Pnt,
    pts2: Pnt,
    istangent: bool,
    tg1: Vec3,
    tg12d: Vec2d,
    tg2: Vec3,
    tg22d: Vec2d,
    ptgui: Pnt,
    d1gui: Vec3,
    d2gui: Vec3,
    nplan: Vec3,
    normtg: f64,
    the_d: f64,
    distmin: f64,
    error: Option<Error>,
}

impl BlendFuncRuled {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: c.clone(),
            pts1: Pnt::default(),
            pts2: Pnt::default(),
            istangent: true,
            tg1: Vec3::default(),
            tg12d: Vec2d::default(),
            tg2: Vec3::default(),
            tg22d: Vec2d::default(),
            ptgui: Pnt::default(),
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            nplan: Vec3::default(),
            normtg: 0.0,
            the_d: 0.0,
            distmin: f64::MAX,
            error: None,
        }
    }

    pub fn nb_equations(&self) -> i32 {
        4
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        let r = self.curv.d2(param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        self.the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        self.istangent = true;
        Ok(())
    }

    pub fn set_bounds(&mut self, _a0: f64, _a1: f64) -> Result<()> {
        Err(Error::NotImplemented("BlendFunc_Ruled::Set"))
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
        let mut valsol = Vector::new(1, 4);
        let mut secmember = Vector::new(1, 4);
        let mut gradsol = Matrix::new(1, 4, 1, 4);
        self.values(sol, &mut valsol, &mut gradsol)?;
        if valsol[1].abs() <= tol && valsol[2].abs() <= tol && valsol[3].abs() <= tol && valsol[4].abs() <= tol {
            // Calcul des tangentes
            let r = self.surf1.d1(sol[1], sol[2])?;
            self.pts1 = r.p;
            let d1u1 = r.d1u;
            let d1v1 = r.d1v;
            let r = self.surf2.d1(sol[3], sol[4])?;
            self.pts2 = r.p;
            let d1u2 = r.d1u;
            let d1v2 = r.d1v;
            let dnplan = linear2(
                1.0 / self.normtg,
                self.d2gui,
                -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
                self.nplan,
            );
            secmember[1] = self.normtg - dnplan.dot(&Vec3::from_points(&self.ptgui, &self.pts1));
            secmember[2] = self.normtg - dnplan.dot(&Vec3::from_points(&self.ptgui, &self.pts2));
            let mut ns = d1u1.crossed(&d1v1);
            let mut ncrossns = self.nplan.crossed(&ns);
            let mut ndotns = self.nplan.dot(&ns);
            let mut norm = ncrossns.magnitude();
            // Derivee de nor1 par rapport au parametre sur la ligne guide
            let mut grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
            let mut temp = linear3(
                (dnplan.dot(&ns) - grosterme * ndotns) / norm,
                self.nplan,
                ndotns / norm,
                dnplan,
                grosterme / norm,
                ns,
            );
            secmember[3] = -(temp.dot(&Vec3::from_points(&self.pts1, &self.pts2)));
            ns = d1u2.crossed(&d1v2);
            ncrossns = self.nplan.crossed(&ns);
            ndotns = self.nplan.dot(&ns);
            norm = ncrossns.magnitude();
            // Derivee de nor2 par rapport au parametre sur la ligne guide
            grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
            temp = linear3(
                (dnplan.dot(&ns) - grosterme * ndotns) / norm,
                self.nplan,
                ndotns / norm,
                dnplan,
                grosterme / norm,
                ns,
            );
            secmember[4] = -(temp.dot(&Vec3::from_points(&self.pts1, &self.pts2)));
            let resol = Gauss::new(&gradsol, 1.0e-20)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.tg1 = linear2(secmember[1], d1u1, secmember[2], d1v1);
                self.tg2 = linear2(secmember[3], d1u2, secmember[4], d1v2);
                self.tg12d.set_coord(secmember[1], secmember[2]);
                self.tg22d.set_coord(secmember[3], secmember[4]);
                self.istangent = false;
            } else {
                self.istangent = true;
            }
            return Ok(true);
        }
        self.istangent = true;
        Ok(false)
    }

    pub fn get_minimal_distance(&self) -> Result<f64> {
        Ok(self.distmin)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        let r = self.surf1.d1(x[1], x[2])?;
        self.pts1 = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let r = self.surf2.d1(x[3], x[4])?;
        self.pts2 = r.p;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let temp = Vec3::from_points(&self.pts1, &self.pts2);
        let mut ns1 = d1u1.crossed(&d1v1);
        let mut ns2 = d1u2.crossed(&d1v2);
        let norm1 = self.nplan.crossed(&ns1).magnitude();
        let norm2 = self.nplan.crossed(&ns2).magnitude();
        ns1 = linear2(self.nplan.dot(&ns1) / norm1, self.nplan, -1.0 / norm1, ns1);
        ns2 = linear2(self.nplan.dot(&ns2) / norm2, self.nplan, -1.0 / norm2, ns2);
        f[1] = (self.nplan.xyz().dot(self.pts1.xyz())) + self.the_d;
        f[2] = (self.nplan.xyz().dot(self.pts2.xyz())) + self.the_d;
        f[3] = temp.dot(&ns1);
        f[4] = temp.dot(&ns2);
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf1.d2(x[1], x[2])?;
        self.pts1 = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let d2u1 = r.d2u;
        let d2v1 = r.d2v;
        let d2uv1 = r.d2uv;
        let r = self.surf2.d2(x[3], x[4])?;
        self.pts2 = r.p;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let d2u2 = r.d2u;
        let d2v2 = r.d2v;
        let d2uv2 = r.d2uv;
        d[(1, 1)] = self.nplan.dot(&d1u1);
        d[(1, 2)] = self.nplan.dot(&d1v1);
        d[(1, 3)] = 0.0;
        d[(1, 4)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = 0.0;
        d[(2, 3)] = self.nplan.dot(&d1u2);
        d[(2, 4)] = self.nplan.dot(&d1v2);
        let ns1 = d1u1.crossed(&d1v1);
        let ns2 = d1u2.crossed(&d1v2);
        let ncrossns1 = self.nplan.crossed(&ns1);
        let ncrossns2 = self.nplan.crossed(&ns2);
        let norm1 = ncrossns1.magnitude();
        let norm2 = ncrossns2.magnitude();
        let ndotns1 = self.nplan.dot(&ns1);
        let ndotns2 = self.nplan.dot(&ns2);
        let nor1 = linear2(ndotns1 / norm1, self.nplan, -1.0 / norm1, ns1);
        let nor2 = linear2(ndotns2 / norm2, self.nplan, -1.0 / norm2, ns2);
        let p1p2 = Vec3::from_points(&self.pts1, &self.pts2);
        // Derivee de nor1 par rapport a u1
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns1.dot(&self.nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul = linear3(
            -(grosterme * ndotns1 - self.nplan.dot(&temp)) / norm1,
            self.nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        d[(3, 1)] = -(d1u1.dot(&nor1)) + p1p2.dot(&resul);
        // Derivee par rapport a v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns1.dot(&self.nplan.crossed(&temp)) / norm1 / norm1;
        resul = linear3(
            -(grosterme * ndotns1 - self.nplan.dot(&temp)) / norm1,
            self.nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        d[(3, 2)] = -(d1v1.dot(&nor1)) + p1p2.dot(&resul);
        d[(3, 3)] = d1u2.dot(&nor1);
        d[(3, 4)] = d1v2.dot(&nor1);
        d[(4, 1)] = -(d1u1.dot(&nor2));
        d[(4, 2)] = -(d1v1.dot(&nor2));
        // Derivee de nor2 par rapport a u2
        temp = d2u2.crossed(&d1v2).added(&d1u2.crossed(&d2uv2));
        grosterme = ncrossns2.dot(&self.nplan.crossed(&temp)) / norm2 / norm2;
        resul = linear3(
            -(grosterme * ndotns2 - self.nplan.dot(&temp)) / norm2,
            self.nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        d[(4, 3)] = d1u2.dot(&nor2) + p1p2.dot(&resul);
        // Derivee par rapport a v2
        temp = d2uv2.crossed(&d1v2).added(&d1u2.crossed(&d2v2));
        grosterme = ncrossns2.dot(&self.nplan.crossed(&temp)) / norm2 / norm2;
        resul = linear3(
            -(grosterme * ndotns2 - self.nplan.dot(&temp)) / norm2,
            self.nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        d[(4, 4)] = d1v2.dot(&nor2) + p1p2.dot(&resul);
        Ok(true)
    }

    pub fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.surf1.d2(x[1], x[2])?;
        self.pts1 = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let d2u1 = r.d2u;
        let d2v1 = r.d2v;
        let d2uv1 = r.d2uv;
        let r = self.surf2.d2(x[3], x[4])?;
        self.pts2 = r.p;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let d2u2 = r.d2u;
        let d2v2 = r.d2v;
        let d2uv2 = r.d2uv;
        let p1p2 = Vec3::from_points(&self.pts1, &self.pts2);
        let ns1 = d1u1.crossed(&d1v1);
        let ns2 = d1u2.crossed(&d1v2);
        let ncrossns1 = self.nplan.crossed(&ns1);
        let ncrossns2 = self.nplan.crossed(&ns2);
        let norm1 = ncrossns1.magnitude();
        let norm2 = ncrossns2.magnitude();
        let ndotns1 = self.nplan.dot(&ns1);
        let ndotns2 = self.nplan.dot(&ns2);
        let nor1 = linear2(ndotns1 / norm1, self.nplan, -1.0 / norm1, ns1);
        let nor2 = linear2(ndotns2 / norm2, self.nplan, -1.0 / norm2, ns2);
        f[1] = (self.nplan.xyz().dot(self.pts1.xyz())) + self.the_d;
        f[2] = (self.nplan.xyz().dot(self.pts2.xyz())) + self.the_d;
        f[3] = p1p2.dot(&nor1);
        f[4] = p1p2.dot(&nor2);
        d[(1, 1)] = self.nplan.dot(&d1u1);
        d[(1, 2)] = self.nplan.dot(&d1v1);
        d[(1, 3)] = 0.0;
        d[(1, 4)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = 0.0;
        d[(2, 3)] = self.nplan.dot(&d1u2);
        d[(2, 4)] = self.nplan.dot(&d1v2);
        // Derivee de nor1 par rapport a u1
        let mut temp = d2u1.crossed(&d1v1).added(&d1u1.crossed(&d2uv1));
        let mut grosterme = ncrossns1.dot(&self.nplan.crossed(&temp)) / norm1 / norm1;
        let mut resul = linear3(
            -(grosterme * ndotns1 - self.nplan.dot(&temp)) / norm1,
            self.nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        d[(3, 1)] = -(d1u1.dot(&nor1)) + p1p2.dot(&resul);
        // Derivee par rapport a v1
        temp = d2uv1.crossed(&d1v1).added(&d1u1.crossed(&d2v1));
        grosterme = ncrossns1.dot(&self.nplan.crossed(&temp)) / norm1 / norm1;
        resul = linear3(
            -(grosterme * ndotns1 - self.nplan.dot(&temp)) / norm1,
            self.nplan,
            grosterme / norm1,
            ns1,
            -1.0 / norm1,
            temp,
        );
        d[(3, 2)] = -(d1v1.dot(&nor1)) + p1p2.dot(&resul);
        d[(3, 3)] = d1u2.dot(&nor1);
        d[(3, 4)] = d1v2.dot(&nor1);
        d[(4, 1)] = -(d1u1.dot(&nor2));
        d[(4, 2)] = -(d1v1.dot(&nor2));
        // Derivee de nor2 par rapport a u2
        temp = d2u2.crossed(&d1v2).added(&d1u2.crossed(&d2uv2));
        grosterme = ncrossns2.dot(&self.nplan.crossed(&temp)) / norm2 / norm2;
        resul = linear3(
            -(grosterme * ndotns2 - self.nplan.dot(&temp)) / norm2,
            self.nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        d[(4, 3)] = d1u2.dot(&nor2) + p1p2.dot(&resul);
        // Derivee par rapport a v2
        temp = d2uv2.crossed(&d1v2).added(&d1u2.crossed(&d2v2));
        grosterme = ncrossns2.dot(&self.nplan.crossed(&temp)) / norm2 / norm2;
        resul = linear3(
            -(grosterme * ndotns2 - self.nplan.dot(&temp)) / norm2,
            self.nplan,
            grosterme / norm2,
            ns2,
            -1.0 / norm2,
            temp,
        );
        d[(4, 4)] = d1v2.dot(&nor2) + p1p2.dot(&resul);
        Ok(true)
    }

    pub fn tangent(&self, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        let r = self.surf2.d1(u2, v2)?;
        let mut d1u = r.d1u;
        let mut d1v = r.d1v;
        let nm_l = d1u.crossed(&d1v);
        let r = self.surf1.d1(u1, v1)?;
        d1u = r.d1u;
        d1v = r.d1v;
        let ns1 = d1u.crossed(&d1v);
        let nm_f = ns1;
        let tg_l = Vec3::from_points(&self.pts1, &self.pts2);
        let tg_f = tg_l;
        Ok((tg_f, tg_l, nm_f, nm_l))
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
            return Err(Error::DomainError("BlendFunc_Ruled::TangentOnS1"));
        }
        Ok(self.tg1)
    }

    pub fn tangent_on_s2(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_Ruled::TangentOnS2"));
        }
        Ok(self.tg2)
    }

    pub fn tangent_2d_on_s1(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_Ruled::Tangent2dOnS1"));
        }
        Ok(self.tg12d)
    }

    pub fn tangent_2d_on_s2(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_Ruled::Tangent2dOnS2"));
        }
        Ok(self.tg22d)
    }

    pub fn get_section(
        &mut self,
        param: f64,
        u1: f64,
        v1: f64,
        u2: f64,
        v2: f64,
        tab_p: &mut [Pnt],
        tab_v: &mut [Vec3],
    ) -> Result<bool> {
        let nb_point = tab_p.len() as i32;
        if nb_point != (tab_v.len() as i32) || nb_point < 2 {
            return Err(Error::Failure("BlendFunc_Ruled::GetSection"));
        }
        let lowp = 1;
        let lowv = 1;
        let mut sol = Vector::new(1, 4);
        let mut valsol = Vector::new(1, 4);
        let mut secmember = Vector::new(1, 4);
        let mut gradsol = Matrix::new(1, 4, 1, 4);
        let r = self.curv.d2(param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        self.the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        sol[1] = u1;
        sol[2] = v1;
        sol[3] = u2;
        sol[4] = v2;
        self.values(&sol, &mut valsol, &mut gradsol)?;
        let r = self.surf1.d1(sol[1], sol[2])?;
        self.pts1 = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let r = self.surf2.d1(sol[3], sol[4])?;
        self.pts2 = r.p;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        secmember[1] = self.normtg - dnplan.dot(&Vec3::from_points(&self.ptgui, &self.pts1));
        secmember[2] = self.normtg - dnplan.dot(&Vec3::from_points(&self.ptgui, &self.pts2));
        let mut ns = d1u1.crossed(&d1v1);
        let mut ncrossns = self.nplan.crossed(&ns);
        let mut ndotns = self.nplan.dot(&ns);
        let mut norm = ncrossns.magnitude();
        // Derivee de nor1 par rapport au parametre sur la ligne guide
        let mut grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
        let mut temp = linear3(
            (dnplan.dot(&ns) - grosterme * ndotns) / norm,
            self.nplan,
            ndotns / norm,
            dnplan,
            grosterme / norm,
            ns,
        );
        secmember[3] = -(temp.dot(&Vec3::from_points(&self.pts1, &self.pts2)));
        ns = d1u2.crossed(&d1v2);
        ncrossns = self.nplan.crossed(&ns);
        ndotns = self.nplan.dot(&ns);
        norm = ncrossns.magnitude();
        // Derivee de nor2 par rapport au parametre sur la ligne guide
        grosterme = ncrossns.dot(&dnplan.crossed(&ns)) / norm / norm;
        temp = linear3(
            (dnplan.dot(&ns) - grosterme * ndotns) / norm,
            self.nplan,
            ndotns / norm,
            dnplan,
            grosterme / norm,
            ns,
        );
        secmember[4] = -(temp.dot(&Vec3::from_points(&self.pts1, &self.pts2)));
        let resol = Gauss::new(&gradsol, 1.0e-20)?;
        if resol.is_done() {
            resol.solve_in_place(&mut secmember)?;
            self.tg1 = linear2(secmember[1], d1u1, secmember[2], d1v1);
            self.tg2 = linear2(secmember[3], d1u2, secmember[4], d1v2);
            tab_p[(lowp - 1) as usize] = self.pts1;
            tab_p[((lowp + nb_point) - 2) as usize] = self.pts2;
            tab_v[(lowv - 1) as usize] = self.tg1;
            tab_v[((lowv + nb_point) - 2) as usize] = self.tg2;
            let _i: i32;
            for i in 2..=nb_point - 1 {
                let lambda = f64::from(i - 1) / f64::from(nb_point - 1);
                (tab_p[((lowp + i) - 2) as usize])
                    .set_xyz(self.pts1.xyz() * (1.0 - lambda) + (self.pts2.xyz() * lambda));
                tab_v[((lowv + i) - 2) as usize] = linear2(1.0 - lambda, self.tg1, lambda, self.tg2);
            }
            return Ok(true);
        }
        Ok(false)
    }

    pub fn is_rational(&self) -> bool {
        false
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Err(Error::NotImplemented("BlendFunc_Ruled::GetSectionSize"))
    }

    pub fn get_minimal_weight(&self, weigths: &mut [f64]) -> Result<()> {
        weigths.fill(1.0);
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
        let nb_poles = 2;
        let nb_knots = 2;
        let degree = 1;
        let nb_poles2d = 2;
        Ok((nb_poles, nb_knots, degree, nb_poles2d))
    }

    pub fn get_tolerance_uv(
        &self,
        bound_tol: f64,
        _a1: f64,
        _a2: f64,
        tol3d: &mut Vector,
        _a4: &mut Vector,
    ) -> Result<()> {
        tol3d.init(bound_tol);
        Ok(())
    }

    pub fn knots(&mut self, t_knots: &mut [f64]) -> Result<()> {
        t_knots[0] = 0.0;
        t_knots[t_knots.len() - 1] = 1.0;
        Ok(())
    }

    pub fn mults(&mut self, t_mults: &mut [i32]) -> Result<()> {
        t_mults[t_mults.len() - 1] = 2;
        t_mults[0] = t_mults[t_mults.len() - 1];
        Ok(())
    }

    pub fn section_d2(
        &mut self,
        _a0: &BlendPoint,
        _a1: &mut [Pnt],
        _a2: &mut [Vec3],
        _a3: &mut [Vec3],
        _a4: &mut [Pnt2d],
        _a5: &mut [Vec2d],
        _a6: &mut [Vec2d],
        _a7: &mut [f64],
        _a8: &mut [f64],
        _a9: &mut [f64],
    ) -> Result<bool> {
        Ok(false)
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
        let lowp = 0;
        let lowp2d = 0;
        poles[lowp] = p.point_on_s1();
        poles[lowp + 1] = p.point_on_s2();
        let (mut u, mut v) = p.parameters_on_s1()?;
        poles2d[lowp2d].set_coord(u, v);
        (u, v) = p.parameters_on_s2()?;
        poles2d[lowp2d + 1].set_coord(u, v);
        weights[lowp] = 1.0;
        weights[lowp + 1] = 1.0;
        if !p.is_tangency_point() {
            d_poles[lowp] = p.tangent_on_s1()?;
            d_poles[lowp + 1] = p.tangent_on_s2()?;
            d_poles2d[lowp2d] = p.tangent_2d_on_s1()?;
            d_poles2d[lowp2d + 1] = p.tangent_2d_on_s2()?;
            d_weights[lowp] = 0.0;
            d_weights[lowp + 1] = 0.0;
            return Ok(true);
        }
        Ok(false)
    }

    pub fn section_d0(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weights: &mut [f64],
    ) -> Result<()> {
        let lowp = 0;
        let lowp2d = 0;
        poles[lowp] = p.point_on_s1();
        poles[lowp + 1] = p.point_on_s2();
        let (mut u, mut v) = p.parameters_on_s1()?;
        poles2d[lowp2d].set_coord(u, v);
        (u, v) = p.parameters_on_s2()?;
        poles2d[lowp2d + 1].set_coord(u, v);
        weights[lowp] = 1.0;
        weights[lowp + 1] = 1.0;
        Ok(())
    }

    pub fn axe_rot(&mut self, prm: f64) -> Result<Ax1> {
        let r = self.curv.d2(prm)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        let dnplan = linear2(
            1.0 / self.normtg,
            self.d2gui,
            -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
            self.nplan,
        );
        let dirax = self.nplan.crossed(&dnplan);
        let mut axrot = Ax1::default();
        axrot.set_direction(Dir::from_vec(dirax)?);
        let mut oriax = Pnt::default();
        oriax.set_xyz(self.ptgui.xyz() + (dnplan.normalized()?.xyz() * (self.normtg / dnplan.magnitude())));
        axrot.set_location(oriax);
        Ok(axrot)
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

    pub fn twist_on_s1(&self) -> Result<bool> {
        Ok(false)
    }

    pub fn twist_on_s2(&self) -> Result<bool> {
        Ok(false)
    }
}

crate::blend_function_set!(BlendFuncRuled);
crate::blend_app_function!(BlendFuncRuled);
crate::blend_function!(BlendFuncRuled);
