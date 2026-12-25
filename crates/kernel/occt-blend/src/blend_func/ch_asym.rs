// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ChAsym`. A chamfer given by a distance and an angle.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::Shape as GeomAbsShape;
use occt_gp::{elclib, precision, Dir, Lin, Pnt, Pnt2d, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Svd, Vector};

use crate::blend::BlendPoint;
use crate::blend_func::next_shape;
use crate::error::{Error, Result};
use crate::linear::{copy_into, linear2, std_min};

/// A chamfer given by a distance and an angle.
pub struct BlendFuncChAsym {
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    curv: CurveAdaptor,
    tcurv: CurveAdaptor,
    param: f64,
    dist1: f64,
    angle: f64,
    tgang: f64,
    nplan: Vec3,
    pt1: Pnt,
    tsurf1: Vec3,
    pt2: Pnt,
    fx: Vector,
    dx: Matrix,
    istangent: bool,
    tg1: Vec3,
    tg12d: Vec2d,
    tg2: Vec3,
    tg22d: Vec2d,
    choix: i32,
    distmin: f64,
    error: Option<Error>,
}

impl BlendFuncChAsym {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            surf1: s1.clone(),
            surf2: s2.clone(),
            curv: c.clone(),
            tcurv: c.clone(),
            param: 0.0,
            dist1: f64::MAX,
            angle: f64::MAX,
            tgang: f64::MAX,
            nplan: Vec3::default(),
            pt1: Pnt::default(),
            tsurf1: Vec3::default(),
            pt2: Pnt::default(),
            fx: Vector::new(1, 4),
            dx: Matrix::new(1, 4, 1, 4),
            istangent: true,
            tg1: Vec3::default(),
            tg12d: Vec2d::default(),
            tg2: Vec3::default(),
            tg22d: Vec2d::default(),
            choix: 0,
            distmin: f64::MAX,
            error: None,
        }
    }

    pub fn nb_equations(&self) -> i32 {
        4
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        self.param = param;
        Ok(())
    }

    pub fn set_bounds(&mut self, first: f64, last: f64) -> Result<()> {
        self.tcurv = self.curv.trim(first, last, 1.0e-12)?;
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
        let mut valsol = Vector::new(1, 4);
        let mut secmember = Vector::new(1, 4);
        let mut gradsol = Matrix::new(1, 4, 1, 4);
        let r = self.tcurv.d2(self.param)?;
        let ptgui = r.p;
        let d1gui = r.d1;
        let d2gui = r.d2;
        let mut normg = d1gui.magnitude();
        let mut np = d1gui.normalized()?;
        let mut dnp = (d2gui - (np * np.dot(&d2gui))).divided(normg);
        if self.choix % 2 != 0 {
            np.reverse();
            dnp.reverse();
            normg = -normg;
        }
        let r = self.surf1.d1(sol[1], sol[2])?;
        self.pt1 = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let nsurf1 = d1u1.crossed(&d1v1);
        self.tsurf1 = nsurf1.crossed(&np);
        let dwtsurf1 = nsurf1.crossed(&dnp);
        let r = self.surf2.d1(sol[3], sol[4])?;
        self.pt2 = r.p;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let pguis1 = Vec3::from_points(&ptgui, &self.pt1);
        let pguis2 = Vec3::from_points(&ptgui, &self.pt2);
        let s1s2 = Vec3::from_points(&self.pt1, &self.pt2);
        let p_sca_inv = 1.0 / self.tsurf1.dot(&s1s2);
        let maxpiv = 1.0e-9;
        let nordu1 = d1u1.magnitude();
        let nordv1 = d1v1.magnitude();
        let mut temp = 2.0 * (nordu1 + nordv1) * s1s2.magnitude() + 2.0 * nordu1 * nordv1;
        self.values(sol, &mut valsol, &mut gradsol)?;
        if valsol[1].abs() < tol
            && valsol[2].abs() < tol
            && valsol[3].abs() < 2.0 * self.dist1 * tol
            && valsol[4].abs() < tol * (1.0 + self.tgang) * p_sca_inv.abs() * temp
        {
            secmember[1] = normg - dnp.dot(&pguis1);
            secmember[2] = normg - dnp.dot(&pguis2);
            secmember[3] = -2.0 * d1gui.dot(&pguis1);
            let cross_vec = self.tsurf1.crossed(&s1s2);
            let f4 = np.dot(&cross_vec) * p_sca_inv;
            temp = dnp.dot(&cross_vec) + np.dot(&dwtsurf1.crossed(&s1s2));
            temp -= f4 * dwtsurf1.dot(&s1s2);
            secmember[4] = p_sca_inv * temp;
            let resol = Gauss::new(&gradsol, maxpiv)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.istangent = false;
            } else {
                let mut sing_rs = Svd::new(&gradsol);
                if sing_rs.is_done() {
                    let dedt = secmember.clone();
                    sing_rs.solve(&dedt, &mut secmember, 1.0e-6)?;
                    self.istangent = false;
                } else {
                    self.istangent = true;
                }
            }
            if !self.istangent {
                self.tg1 = linear2(secmember[1], d1u1, secmember[2], d1v1);
                self.tg2 = linear2(secmember[3], d1u2, secmember[4], d1v2);
                self.tg12d.set_coord(secmember[1], secmember[2]);
                self.tg22d.set_coord(secmember[3], secmember[4]);
            }
            self.distmin = std_min(self.distmin, self.pt1.distance(&self.pt2));
            return Ok(true);
        }
        self.istangent = true;
        Ok(false)
    }

    pub fn get_minimal_distance(&self) -> Result<f64> {
        Ok(self.distmin)
    }

    pub fn compute_values(&mut self, x: &Vector, deg_f: i32, deg_l: i32) -> Result<bool> {
        if deg_f > deg_l {
            return Ok(false);
        }
        let d1u1: Vec3;
        let d1v1: Vec3;
        let mut d2u1 = Vec3::default();
        let mut d2v1 = Vec3::default();
        let mut d2uv1 = Vec3::default();
        let mut d1u2 = Vec3::default();
        let mut d1v2 = Vec3::default();
        let r = self.tcurv.d1(self.param)?;
        let ptgui = r.p;
        let d1gui = r.d1;
        self.nplan = d1gui.normalized()?;
        let mut np = self.nplan;
        if self.choix % 2 != 0 {
            np.reverse();
        }
        if (deg_f == 0) && (deg_l == 0) {
            let r = self.surf1.d1(x[1], x[2])?;
            self.pt1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            self.pt2 = self.surf2.value(x[3], x[4])?;
        } else {
            let r = self.surf1.d2(x[1], x[2])?;
            self.pt1 = r.p;
            d1u1 = r.d1u;
            d1v1 = r.d1v;
            d2u1 = r.d2u;
            d2v1 = r.d2v;
            d2uv1 = r.d2uv;
            let r = self.surf2.d1(x[3], x[4])?;
            self.pt2 = r.p;
            d1u2 = r.d1u;
            d1v2 = r.d1v;
        }
        let nsurf1 = d1u1.crossed(&d1v1);
        self.tsurf1 = nsurf1.crossed(&np);
        //, tempVec;
        let nps1 = Vec3::from_points(&ptgui, &self.pt1);
        let s1s2 = Vec3::from_points(&self.pt1, &self.pt2);
        let p_sca_inv = 1.0 / self.tsurf1.dot(&s1s2);
        let f4 = np.dot(&self.tsurf1.crossed(&s1s2)) * p_sca_inv;
        if deg_f == 0 {
            let dist = ptgui.xyz().dot(np.xyz());
            self.fx[1] = self.pt1.xyz().dot(np.xyz()) - dist;
            self.fx[2] = self.pt2.xyz().dot(np.xyz()) - dist;
            self.fx[3] = self.dist1 * self.dist1 - nps1.square_magnitude();
            self.fx[4] = self.tgang - f4;
        }
        if deg_l == 1 {
            let d1utsurf1 = (d2u1.crossed(&d1v1) + d1u1.crossed(&d2uv1)).crossed(&np);
            let d1vtsurf1 = (d2uv1.crossed(&d1v1) + d1u1.crossed(&d2v1)).crossed(&np);
            self.dx[(1, 1)] = np.dot(&d1u1);
            self.dx[(1, 2)] = np.dot(&d1v1);
            self.dx[(1, 3)] = 0.0;
            self.dx[(1, 4)] = 0.0;
            self.dx[(2, 1)] = 0.0;
            self.dx[(2, 2)] = 0.0;
            self.dx[(2, 3)] = np.dot(&d1u2);
            self.dx[(2, 4)] = np.dot(&d1v2);
            let temp_vec = nps1 * (-2.0);
            self.dx[(3, 1)] = d1u1.dot(&temp_vec);
            self.dx[(3, 2)] = d1v1.dot(&temp_vec);
            self.dx[(3, 3)] = 0.0;
            self.dx[(3, 4)] = 0.0;
            let mut temp = f4 * (d1utsurf1.dot(&s1s2) - self.tsurf1.dot(&d1u1));
            temp += np.dot(&(self.tsurf1.crossed(&d1u1) - d1utsurf1.crossed(&s1s2)));
            self.dx[(4, 1)] = temp * p_sca_inv;
            temp = f4 * (d1vtsurf1.dot(&s1s2) - self.tsurf1.dot(&d1v1));
            temp += np.dot(&(self.tsurf1.crossed(&d1v1) - d1vtsurf1.crossed(&s1s2)));
            self.dx[(4, 2)] = temp * p_sca_inv;
            temp = f4 * self.tsurf1.dot(&d1u2) - np.dot(&self.tsurf1.crossed(&d1u2));
            self.dx[(4, 3)] = temp * p_sca_inv;
            temp = f4 * self.tsurf1.dot(&d1v2) - np.dot(&self.tsurf1.crossed(&d1v2));
            self.dx[(4, 4)] = temp * p_sca_inv;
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

    pub fn point_on_s1(&self) -> Pnt {
        self.pt1
    }

    pub fn point_on_s2(&self) -> Pnt {
        self.pt2
    }

    pub fn is_tangency_point(&self) -> bool {
        self.istangent
    }

    pub fn tangent_on_s1(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ChAsym::TangentOnS1"));
        }
        Ok(self.tg1)
    }

    pub fn tangent_2d_on_s1(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ChAsym::Tangent2dOnS1"));
        }
        Ok(self.tg12d)
    }

    pub fn tangent_on_s2(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ChAsym::TangentOnS2"));
        }
        Ok(self.tg2)
    }

    pub fn tangent_2d_on_s2(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ChAsym::Tangent2dOnS2"));
        }
        Ok(self.tg22d)
    }

    pub fn twist_on_s1(&self) -> Result<bool> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ChAsym::TwistOnS1"));
        }
        Ok(self.tg1.dot(&self.nplan) < 0.0)
    }

    pub fn twist_on_s2(&self) -> Result<bool> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ChAsym::TwistOnS2"));
        }
        Ok(self.tg2.dot(&self.nplan) < 0.0)
    }

    pub fn tangent(&self, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        let mut rev_f = false;
        let mut rev_l = false;
        let r = self.tcurv.d1(self.param)?;
        let d1gui = r.d1;
        let np = d1gui.normalized()?;
        let r = self.surf1.d1(u1, v1)?;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let nm_f = d1u1.crossed(&d1v1);
        let r = self.surf2.d1(u2, v2)?;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let nm_l = d1u2.crossed(&d1v2);
        let mut tg_f = np.crossed(&nm_f).normalized()?;
        let mut tg_l = np.crossed(&nm_l).normalized()?;
        if (self.choix == 2) || (self.choix == 5) {
            rev_f = true;
            rev_l = true;
        }
        if (self.choix == 4) || (self.choix == 7) {
            rev_l = true;
        }
        if (self.choix == 3) || (self.choix == 8) {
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

    pub fn section_lin(&mut self, _a0: f64, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(f64, f64, Lin)> {
        let pt1 = self.surf1.value(u1, v1)?;
        let pt2 = self.surf2.value(u2, v2)?;
        let dir = Dir::from_vec(Vec3::from_points(&pt1, &pt2))?;
        let mut c = Lin::default();
        c.set_location(pt1);
        c.set_direction(dir);
        let pdeb = 0.0;
        let pfin = elclib::line_parameter(c.position(), &pt2);
        Ok((pdeb, pfin, c))
    }

    pub fn is_rational(&self) -> bool {
        false
    }

    pub fn get_section_size(&self) -> Result<f64> {
        Err(Error::NotImplemented("BlendFunc_ChAsym::GetSectionSize"))
    }

    pub fn get_minimal_weight(&self, weights: &mut [f64]) -> Result<()> {
        weights.fill(1.0);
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
        let nb_poles2d = 2;
        let nb_knots = 2;
        let degree = 1;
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
        t_knots[1] = 1.0;
        Ok(())
    }

    pub fn mults(&mut self, t_mults: &mut [i32]) -> Result<()> {
        t_mults[0] = 2;
        t_mults[1] = 2;
        Ok(())
    }

    pub fn section_d0(
        &mut self,
        p: &BlendPoint,
        poles: &mut [Pnt],
        poles2d: &mut [Pnt2d],
        weights: &mut [f64],
    ) -> Result<()> {
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        let mut x = Vector::new(1, 4);
        let mut f = Vector::new(1, 4);
        let (u1, v1) = p.parameters_on_s1()?;
        let (u2, v2) = p.parameters_on_s2()?;
        x[1] = u1;
        x[2] = v1;
        x[3] = u2;
        x[4] = v2;
        poles2d[0].set_coord(u1, v1);
        poles2d[poles2d.len() - 1].set_coord(u2, v2);
        self.set_param(prm)?;
        self.value(&x, &mut f)?;
        poles[low] = self.point_on_s1();
        poles[upp] = self.point_on_s2();
        weights[low] = 1.0;
        weights[upp] = 1.0;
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
        let mut sol = Vector::new(1, 4);
        let mut valsol = Vector::new(1, 4);
        let mut secmember = Vector::new(1, 4);
        let mut gradsol = Matrix::new(1, 4, 1, 4);
        let prm = p.parameter();
        let low = 0;
        let upp = poles.len() - 1;
        (sol[1], sol[2]) = p.parameters_on_s1()?;
        (sol[3], sol[4]) = p.parameters_on_s2()?;
        self.set_param(prm)?;
        poles2d[0].set_coord(sol[1], sol[2]);
        poles2d[poles2d.len() - 1].set_coord(sol[3], sol[4]);
        poles[low] = self.point_on_s1();
        poles[upp] = self.point_on_s2();
        weights[low] = 1.0;
        weights[upp] = 1.0;
        let r = self.tcurv.d2(self.param)?;
        let ptgui = r.p;
        let d1gui = r.d1;
        let d2gui = r.d2;
        let mut normg = d1gui.magnitude();
        let mut np = d1gui.normalized()?;
        let mut dnp = (d2gui - (np * np.dot(&d2gui))).divided(normg);
        if self.choix % 2 != 0 {
            np.reverse();
            dnp.reverse();
            normg = -normg;
        }
        let r = self.surf1.d1(sol[1], sol[2])?;
        self.pt1 = r.p;
        let d1u1 = r.d1u;
        let d1v1 = r.d1v;
        let nsurf1 = d1u1.crossed(&d1v1);
        self.tsurf1 = nsurf1.crossed(&np);
        let dwtsurf1 = nsurf1.crossed(&dnp);
        let r = self.surf2.d1(sol[3], sol[4])?;
        self.pt2 = r.p;
        let d1u2 = r.d1u;
        let d1v2 = r.d1v;
        let pguis1 = Vec3::from_points(&ptgui, &self.pt1);
        let pguis2 = Vec3::from_points(&ptgui, &self.pt2);
        let s1s2 = Vec3::from_points(&self.pt1, &self.pt2);
        let p_sca_inv = 1.0 / self.tsurf1.dot(&s1s2);
        let maxpiv = 1.0e-9;
        let nordu1 = d1u1.magnitude();
        let nordv1 = d1v1.magnitude();
        let mut temp = 2.0 * (nordu1 + nordv1) * s1s2.magnitude() + 2.0 * nordu1 * nordv1;
        self.values(&sol, &mut valsol, &mut gradsol)?;
        secmember[1] = normg - dnp.dot(&pguis1);
        secmember[2] = normg - dnp.dot(&pguis2);
        secmember[3] = -2.0 * d1gui.dot(&pguis1);
        let cross_vec = self.tsurf1.crossed(&s1s2);
        let f4 = np.dot(&cross_vec) * p_sca_inv;
        temp = dnp.dot(&cross_vec) + np.dot(&dwtsurf1.crossed(&s1s2));
        temp -= f4 * dwtsurf1.dot(&s1s2);
        secmember[4] = p_sca_inv * temp;
        let resol = Gauss::new(&gradsol, maxpiv)?;
        if resol.is_done() {
            resol.solve_in_place(&mut secmember)?;
            self.istangent = false;
        } else {
            let mut sing_rs = Svd::new(&gradsol);
            if sing_rs.is_done() {
                let dedt = secmember.clone();
                sing_rs.solve(&dedt, &mut secmember, 1.0e-6)?;
                self.istangent = false;
            } else {
                self.istangent = true;
            }
        }
        if !self.istangent {
            self.tg1 = linear2(secmember[1], d1u1, secmember[2], d1v1);
            self.tg2 = linear2(secmember[3], d1u2, secmember[4], d1v2);
            self.tg12d.set_coord(secmember[1], secmember[2]);
            self.tg22d.set_coord(secmember[3], secmember[4]);
        }
        self.distmin = std_min(self.distmin, self.pt1.distance(&self.pt2));
        if !self.istangent {
            d_poles2d[0].set_coord(self.tangent_2d_on_s1()?.x(), self.tangent_2d_on_s1()?.y());
            d_poles2d[poles2d.len() - 1].set_coord(self.tangent_2d_on_s2()?.x(), self.tangent_2d_on_s2()?.y());
            d_poles[low] = self.tangent_on_s1()?;
            d_poles[upp] = self.tangent_on_s2()?;
            d_weights[low] = 0.0;
            d_weights[upp] = 0.0;
        }
        Ok(!self.istangent)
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

    pub fn set(&mut self, dist1: f64, angle: f64, choix: i32) {
        self.dist1 = dist1.abs();
        self.angle = angle;
        self.tgang = angle.tan();
        self.choix = choix;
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

crate::blend_function_set!(BlendFuncChAsym);
crate::blend_app_function!(BlendFuncChAsym);
crate::blend_function!(BlendFuncChAsym);
