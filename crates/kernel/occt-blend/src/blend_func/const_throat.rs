// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BlendFunc_ConstThroat`. A symmetric chamfer of constant throat.

use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Vec2d, Vec3};
use occt_math::{Gauss, Matrix, Vector};

use crate::blend_func::gen_chamfer::gen_chamfer_methods;
use crate::blend_func::BlendFuncGenChamfer;
use crate::error::{Error, Result};
use crate::linear::{linear2, std_min};

/// A symmetric chamfer of constant throat.
pub struct BlendFuncConstThroat {
    pub(crate) base: BlendFuncGenChamfer,
    pub(crate) pts1: Pnt,
    pub(crate) pts2: Pnt,
    pub(crate) d1u1: Vec3,
    pub(crate) d1v1: Vec3,
    pub(crate) d1u2: Vec3,
    pub(crate) d1v2: Vec3,
    pub(crate) istangent: bool,
    pub(crate) tg1: Vec3,
    pub(crate) tg12d: Vec2d,
    pub(crate) tg2: Vec3,
    pub(crate) tg22d: Vec2d,
    pub(crate) param: f64,
    pub(crate) throat: f64,
    pub(crate) ptgui: Pnt,
    pub(crate) nplan: Vec3,
    pub(crate) normtg: f64,
    pub(crate) the_d: f64,
    pub(crate) d1gui: Vec3,
    pub(crate) d2gui: Vec3,
    pub(crate) error: Option<Error>,
}

impl BlendFuncConstThroat {
    pub fn new(s1: SurfaceAdaptor, s2: SurfaceAdaptor, c: CurveAdaptor) -> Self {
        Self {
            base: BlendFuncGenChamfer::new(s1, s2, c),
            pts1: Pnt::default(),
            pts2: Pnt::default(),
            d1u1: Vec3::default(),
            d1v1: Vec3::default(),
            d1u2: Vec3::default(),
            d1v2: Vec3::default(),
            istangent: false,
            tg1: Vec3::default(),
            tg12d: Vec2d::default(),
            tg2: Vec3::default(),
            tg22d: Vec2d::default(),
            param: 0.0,
            throat: 0.0,
            ptgui: Pnt::default(),
            nplan: Vec3::default(),
            normtg: 0.0,
            the_d: 0.0,
            d1gui: Vec3::default(),
            d2gui: Vec3::default(),
            error: None,
        }
    }

    pub fn set(&mut self, a_throat: f64, _a1: f64, choix: i32) {
        self.throat = a_throat;
        self.base.choix = choix;
    }

    pub fn set_param(&mut self, param: f64) -> Result<()> {
        self.param = param;
        let r = self.base.curv.d2(self.param)?;
        self.ptgui = r.p;
        self.d1gui = r.d1;
        self.d2gui = r.d2;
        self.normtg = self.d1gui.magnitude();
        self.nplan = self.d1gui.normalized()?;
        self.the_d = -(self.nplan.xyz().dot(self.ptgui.xyz()));
        Ok(())
    }

    pub fn is_solution(&mut self, sol: &Vector, tol: f64) -> Result<bool> {
        let mut secmember = Vector::new(1, 4);
        let mut valsol = Vector::new(1, 4);
        let mut gradsol = Matrix::new(1, 4, 1, 4);
        self.value(sol, &mut valsol)?;
        self.derivatives(sol, &mut gradsol)?;
        self.base.tol = tol;
        if valsol[1].abs() <= tol
            && valsol[2].abs() <= tol
            && valsol[3].abs() <= tol * tol
            && valsol[4].abs() <= tol * tol
        {
            let dnplan = linear2(
                1.0 / self.normtg,
                self.d2gui,
                -1.0 / self.normtg * (self.nplan.dot(&self.d2gui)),
                self.nplan,
            );
            let mut temp1 = Vec3::default();
            temp1.set_xyz(self.pts1.xyz() - self.ptgui.xyz());
            let mut temp2 = Vec3::default();
            temp2.set_xyz(self.pts2.xyz() - self.ptgui.xyz());
            let mut tempmid = Vec3::default();
            tempmid.set_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz());
            let r = self.base.surf1.d1(sol[1], sol[2])?;
            self.pts1 = r.p;
            self.d1u1 = r.d1u;
            self.d1v1 = r.d1v;
            let r = self.base.surf2.d1(sol[3], sol[4])?;
            self.pts2 = r.p;
            self.d1u2 = r.d1u;
            self.d1v2 = r.d1v;
            secmember[1] = self.nplan.dot(&self.d1gui) - dnplan.dot(&temp1);
            secmember[2] = self.nplan.dot(&self.d1gui) - dnplan.dot(&temp2);
            secmember[3] = 2.0 * self.d1gui.dot(&tempmid);
            secmember[4] = 2.0 * self.d1gui.dot(&temp2) - 2.0 * self.d1gui.dot(&temp1);
            let resol = Gauss::new(&gradsol, 1.0e-20)?;
            if resol.is_done() {
                resol.solve_in_place(&mut secmember)?;
                self.tg1 = linear2(secmember[1], self.d1u1, secmember[2], self.d1v1);
                self.tg2 = linear2(secmember[3], self.d1u2, secmember[4], self.d1v2);
                self.tg12d.set_coord(secmember[1], secmember[2]);
                self.tg22d.set_coord(secmember[3], secmember[4]);
                self.istangent = false;
            } else {
                self.istangent = true;
            }
            self.base.distmin = std_min(self.base.distmin, self.pts1.distance(&self.pts2));
            return Ok(true);
        }
        Ok(false)
    }

    pub fn value(&mut self, x: &Vector, f: &mut Vector) -> Result<bool> {
        self.pts1 = self.base.surf1.d0(x[1], x[2])?;
        self.pts2 = self.base.surf2.d0(x[3], x[4])?;
        f[1] = self.nplan.xyz().dot(self.pts1.xyz()) + self.the_d;
        f[2] = self.nplan.xyz().dot(self.pts2.xyz()) + self.the_d;
        let ptmid = Pnt::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0));
        let vmid = Vec3::from_points(&self.ptgui, &ptmid);
        f[3] = vmid.square_magnitude() - self.throat * self.throat;
        let vref1 = Vec3::from_points(&self.ptgui, &self.pts1);
        let vref2 = Vec3::from_points(&self.ptgui, &self.pts2);
        f[4] = vref1.square_magnitude() - vref2.square_magnitude();
        Ok(true)
    }

    pub fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> Result<bool> {
        let r = self.base.surf1.d1(x[1], x[2])?;
        self.pts1 = r.p;
        self.d1u1 = r.d1u;
        self.d1v1 = r.d1v;
        let r = self.base.surf2.d1(x[3], x[4])?;
        self.pts2 = r.p;
        self.d1u2 = r.d1u;
        self.d1v2 = r.d1v;
        d[(1, 1)] = self.nplan.dot(&self.d1u1);
        d[(1, 2)] = self.nplan.dot(&self.d1v1);
        d[(1, 3)] = 0.0;
        d[(1, 4)] = 0.0;
        d[(2, 1)] = 0.0;
        d[(2, 2)] = 0.0;
        d[(2, 3)] = self.nplan.dot(&self.d1u2);
        d[(2, 4)] = self.nplan.dot(&self.d1v2);
        d[(3, 1)] = Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1u1);
        d[(3, 2)] = Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1v1);
        d[(3, 3)] = Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1u2);
        d[(3, 4)] = Vec3::from_xyz((self.pts1.xyz() + self.pts2.xyz()).divided(2.0) - self.ptgui.xyz()).dot(&self.d1v2);
        d[(4, 1)] = 2.0 * Vec3::from_points(&self.ptgui, &self.pts1).dot(&self.d1u1);
        d[(4, 2)] = 2.0 * Vec3::from_points(&self.ptgui, &self.pts1).dot(&self.d1v1);
        d[(4, 3)] = -2.0 * Vec3::from_points(&self.ptgui, &self.pts2).dot(&self.d1u2);
        d[(4, 4)] = -2.0 * Vec3::from_points(&self.ptgui, &self.pts2).dot(&self.d1v2);
        Ok(true)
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
            return Err(Error::DomainError("BlendFunc_ConstThroat::TangentOnS1"));
        }
        Ok(self.tg1)
    }

    pub fn tangent_on_s2(&self) -> Result<Vec3> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ConstThroat::TangentOnS2"));
        }
        Ok(self.tg2)
    }

    pub fn tangent_2d_on_s1(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ConstThroat::Tangent2dOnS1"));
        }
        Ok(self.tg12d)
    }

    pub fn tangent_2d_on_s2(&self) -> Result<Vec2d> {
        if self.istangent {
            return Err(Error::DomainError("BlendFunc_ConstThroat::Tangent2dOnS2"));
        }
        Ok(self.tg22d)
    }

    pub fn tangent(&self, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(Vec3, Vec3, Vec3, Vec3)> {
        let mut rev_f = false;
        let mut rev_l = false;
        let r = self.base.surf1.d1(u1, v1)?;
        let mut d1u = r.d1u;
        let mut d1v = r.d1v;
        let nm_f = d1u.crossed(&d1v);
        let r = self.base.surf2.d1(u2, v2)?;
        d1u = r.d1u;
        d1v = r.d1v;
        let nm_l = d1u.crossed(&d1v);
        let mut tg_f = self.nplan.crossed(&nm_f).normalized()?;
        let mut tg_l = self.nplan.crossed(&nm_l).normalized()?;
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
        Err(Error::NotImplemented("BlendFunc_ConstThroat::GetSectionSize"))
    }
}

gen_chamfer_methods!(BlendFuncConstThroat, base);

crate::blend_function_set!(BlendFuncConstThroat);
crate::blend_app_function!(BlendFuncConstThroat);
crate::blend_function!(BlendFuncConstThroat);
